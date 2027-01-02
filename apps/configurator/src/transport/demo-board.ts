import {
  BATTERY_STATES,
  CALIBRATE_ALL_FACES,
  CALIBRATE_NO_SESSION,
  CALIBRATE_NO_STEP,
  CALIBRATE_RESULT,
  CalibrateStatus,
  CalibrateVerb,
  Command,
  InfoStatus,
  MAX_PAYLOAD,
  LOG_STREAM_MAX_HZ,
  LogStreamStatus,
  MISSION_NO_INDEX,
  MissionStatus,
  MissionVerb,
  MOTOR_ENTRY_BYTES,
  MOTOR_MAX,
  MotorFlag,
  MotorStatus,
  ParamType,
  RcFlag,
  RcStatus,
  RcSwitch,
  SENSOR_NAME_LENGTH,
  SENSOR_TOPICS,
  Sensor,
  SensorStatus,
  SetStatus,
  TELEMETRY_MAX_HZ,
  UNKNOWN_COMMAND,
  OUTPUT_TEST_MAX_MS,
  OUTPUT_TEST_MAX_PCT,
  OutputInfoStatus,
  OutputKind,
  OutputTestOp,
  OutputTestStatus,
  PreflightStatus,
  PreflightVerdict,
  PREFLIGHT_NAME_MAX,
} from '../protocol/constants';
import { Feature } from '../protocol/features';
import { buildFrame, FrameDecoder, isResponse, type Frame } from '../protocol/frame';
import { paramsHash } from '../protocol/params-hash';

/**
 * A synthetic AerialKit that answers the real protocol.
 *
 * This exists so the app can be used, tested and demonstrated with no board, no
 * simulator and no companion process — from a phone, from a static host, from a
 * browser with no Web Serial. It is a *board simulator*, not a mock of the UI:
 * it produces frames the same decoder parses and answers commands the same
 * client sends, so the whole path from a click to a rendered number is real.
 *
 * The one thing it must never do is pass for hardware. Two rules hold that
 * line, and both are enforced by tests rather than by intention:
 *
 *  1. **It says so on the wire.** Its product string is `aerialkit-demo`, not
 *     the `aerialkit-f405` the capture recorded — the file it is built from
 *     carries both, so the difference is checkable rather than remembered.
 *     Anything that identifies the board therefore carries the word "demo"
 *     without the UI having to add it.
 *  2. **It is disarmed on boot**, where the firmware's simulator boots armed.
 *     The write gate is the most important behaviour in this app and a demo
 *     that cannot show it closing is a demo that hides the feature. The UI
 *     offers a switch for it, labelled as a demo control, because AerialKit has
 *     no "arm me" command over the config link and inventing one here would
 *     teach a person a command that does not exist.
 *
 * Everything else mirrors the device, including the parts that are inconvenient
 * — `param save` succeeds and clears the changed count, because that is what
 * the board this is standing in for does. Whether anything survives a reload is
 * a fact about the *transport*, and it is stated there, once, in the identity
 * strip. A demo that lied at the protocol layer to make a point at the identity
 * layer would break the app's own tests in the process.
 */

export interface DemoParameter {
  readonly name: string;
  readonly value: string;
  /** What `defaults` would restore. The demo board starts here. */
  readonly default?: string;
  readonly help?: string;
  readonly type?: 'float' | 'u32';
  readonly decimals?: number;
  readonly min?: number | null;
  readonly max?: number | null;
  /** `AK_PARAM_GROUP_*`, the number the board serves over `param info` and a
   *  client renders under its own name for. Omitted means 0 (`none`), which the
   *  app shows as "unknown group" rather than filing under a neighbour. */
  readonly group?: number;
}

export interface DemoBoardOptions {
  readonly parameters?: readonly DemoParameter[];
  readonly product?: string;
  /**
   * The `AK_PROTO_FEATURE_*` word this board reports, or **`null` to answer a
   * `hello` that ends before the field** — the shape a board predating it
   * sends.
   *
   * The two are kept apart on purpose, and the option exists so the "old
   * firmware" path can be driven against a real peer rather than against a
   * mock of one: `null` here produces the byte sequence an old board produces,
   * and everything downstream of it — the parser, the session, the tab rail —
   * has to cope. Omitted means the default below, which mirrors `main.c`.
   */
  readonly features?: number | null;
  /** `ak_params_hash` of this board's table. Omitted means it is computed from
   *  the table, the same way the firmware computes it. */
  readonly configHash?: number;
  /** When false, `param save` answers "nowhere to save". The default mirrors a
   *  board with storage; tests drive the refusal with this. */
  readonly canSave?: boolean;
  /** How many records each log holds. Index 0 fast, 1 long, 2 flash. A `null`
   *  entry means this device does not have that log at all, which the board
   *  reports as a refusal rather than as an empty log — two different answers. */
  readonly logCounts?: readonly (number | null)[];
  /**
   * How long a record this board's logs hold, in bytes. The default is the
   * firmware's current record, 91; `87` makes it answer the way a board from
   * before roadmap 6.3 answers, with nothing after the pack voltage, `66` the
   * way one from before roadmap 4.1 answers, with nothing after the notch columns, and `51`
   * the way one from before roadmap 2.4 answers, with nothing after the
   * longitude.
   *
   * **This is deliberately not tied to `features`.** The capability word and
   * the record's length moved in different changes, and a board exists in
   * history that carried the word and sent 51-byte records — so making one
   * option imply the other would be this file asserting something about the
   * firmware that was never true. A test that wants the old shape asks for the
   * old shape.
   *
   * It exists because "the record has no version of its own, so its length is
   * the version statement" is a claim the app makes on every read, and a claim
   * with no peer to be tested against is a claim nobody has checked: with this
   * set, `parseLogRecord` takes its version-2 path — absent filtering columns,
   * not zeroed ones — against a real board rather than a mock of one.
   *
   * **It changes the record's shape and nothing else.** A board that predates
   * roadmap 2.4 also held more records, because a shorter record fits more per
   * sector — so a test that wants the whole old board passes `logCounts` too.
   * Inferring one from the other here would be this file deciding a pair of
   * facts that moved independently in the firmware, and it would break the
   * derivation in a flash-capacity check (not in this repository), which reads `DEFAULT_LOG_COUNTS`
   * as a statement about the ring this firmware has.
   */
  readonly logRecordBytes?: number;
  /**
   * What this board's receiver input is: `crsf`, `sbus`, or **`null` for a
   * board with no receiver port at all**, which answers `rc channels` with
   * `AK_PROTO_RC_NONE` — one byte, and nothing after it.
   *
   * That third case is not decoration. "No receiver port" and "a receiver that
   * has never framed" are different faults with different fixes, and a
   * simulator that could only produce the second would leave the first
   * untestable against a real peer.
   */
  readonly receiver?: 'crsf' | 'sbus' | null;
  /**
   * Whether this board's *link* can carry pushed frames at all — the
   * firmware's `can_stream`, which `main.c` sets on the network link and
   * deliberately not on the console's.
   *
   * Default true, because a demo board in a page is the network link's shape: a
   * socket a client writes requests into. **False is the console's answer**, and
   * it is worth being able to produce, because the difference between the two
   * links is the one thing about `LOG_STREAM` a person gets wrong: a subscribe
   * over a wire somebody is typing at is answered `0, source, 0, 0, 0` — a zero
   * rate, not an error and not a refusal — and the app has a separate sentence
   * for it. Without this option that sentence has no peer to be tested against.
   *
   * It is not a capability bit and must not be confused with one: the board
   * still *claims* `LOG_STREAM` and still answers the opcode. What it cannot do
   * is push.
   */
  readonly canStream?: boolean;
  /**
   * Which sensors this board has fitted, by topic.
   *
   * Omitted means all five are present, which is what `aerialkit-fw-sim` has.
   * `false` for a topic makes the board answer `present: 0` with no body — the
   * middle of the three answers, and the one worth being able to drive: a board
   * that knows the question and has nothing in the socket is a different thing
   * from a firmware that has never heard of the topic at all, and telling a
   * person it is the wrong one sends them to update firmware that is current.
   */
  readonly sensors?: Partial<Record<Sensor, boolean>>;
  /**
   * The checklist this board serves, instead of the one it builds from its own
   * state.
   *
   * Omitted means `buildChecklist()` — twenty-four lines in `preflight_build`'s
   * order, which is what the shipped demo board answers and what the app's
   * tests count on. An override exists for the same reason `sensors` and
   * `logCounts` do: some boards have shapes this one does not, and a test for
   * the paging path needs a sentence longer than a frame.
   *
   * **A line over `AK_PROTO_MAX_PAYLOAD - 8 - name` bytes is the case worth
   * driving.** Every sentence the demo board builds fits one page, so without
   * this the offset walk in both the board and the session would be code no
   * test in this repository ever executes end to end.
   */
  readonly preflight?: readonly DemoPreflightLine[];
  /**
   * Whether this board has a navigator at all.
   *
   * Default true, which is what `main.c` wires on a board built with navigation.
   * `false` models `io->mission == 0` and makes the dispatch answer
   * `AK_PROTO_MISSION_NO_NAV` — **which is a different answer from an empty
   * mission**, and the difference is the one worth being able to produce: a
   * board with no navigator and a board whose list happens to be empty both
   * report a count of zero, and telling a person the wrong one sends them to
   * write waypoints they cannot fly. The app has a separate sentence for it and
   * without this option that sentence has no peer to be tested against.
   */
  readonly navigator?: boolean;
  /**
   * What this board can hear from its ESCs, or **`null` for a board with no
   * telemetry path at all** — which answers `motor telemetry` with
   * `AK_PROTO_MOTOR_NONE`: one byte, and nothing after it.
   *
   * That second case is the shape of **every firmware board in the tree**, and
   * it is the reason this option exists rather than a default alone. No board
   * has a DShot capture port, so `io->motor_telemetry` is null everywhere and
   * every real board answers the one byte. A simulator that could only produce
   * a reading would leave the app's most common real answer untestable against
   * a real peer — the same argument `receiver` and `sensors` make.
   *
   * Omitted means the four-motor reading below, which is what the shipped demo
   * board answers. It is *synthetic* and the panel says so: this board is a
   * page, not an aircraft, and it has no ESCs to hear.
   */
  readonly motors?: readonly DemoMotorReading[] | null;
  /**
   * The pole count this board reports, or `0` for a board that does not know
   * one.
   *
   * `0` is the case worth being able to drive, because it is the whole reason
   * `poles` is on the wire: with no pole count the board cannot turn eRPM into
   * RPM, so the `RPM` flag stays clear on every motor and the panel says why.
   * The console refuses to assume the fourteen poles an aircraft motor usually
   * has, and this option is how the app is held to the same refusal.
   */
  readonly motorPoles?: number;
}

/** One motor's entry in this board's synthetic `motor telemetry` reply. */
export interface DemoMotorReading {
  /** False models an ESC that has never answered: the `MEASURED` flag clear and
   *  every number zero, which is *not* the same as an ESC reporting zero. */
  readonly heard?: boolean;
  readonly erpm?: number;
  readonly temperature?: number;
  readonly maxTemperature?: number;
  readonly millivolts?: number;
  readonly milliamps?: number;
  readonly packets?: number;
  readonly invalid?: number;
}

/**
 * The record's length on the wire: 91 bytes since version 5, which is version
 * 4's 87 and the supervisor's byte and the shadow's three torques roadmap 6.3
 * added. Version 4 was version 3's 66 and the controller's tail roadmap 4.1 added — the loop's microsecond
 * clock, the rate setpoints, the P, I and D terms and the pack voltage. Version
 * 3 was version 2's 51 and the filtering tail roadmap 2.4 added — the filtered
 * gyro, the dynamic notch's centres and which axes engaged it.
 *
 * The record carries no version of its own. Its *length* is the version
 * statement, so a client tells them apart by how much the frame held: 91 is
 * version 5, exactly 87 version 4, exactly 66 version 3, exactly 51 version 2 (whose missing columns
 * are absent, which is a different claim from zero), and anything else is a
 * record that was cut short. `apps/configurator/src/protocol/messages.ts` makes that decision, and
 * so does `firmware/tools/akproto.py`.
 */
const LOG_RECORD_BYTES = 91;

/** Version 4's record, which is version 5's first 87 bytes. */
const LOG_RECORD_V4_BYTES = 87;

/** Version 3's record, which is version 4's first 66 bytes. */
const LOG_RECORD_V3_BYTES = 66;

/** Version 2's record, which is version 3's first 51 bytes. A board from
 *  before roadmap 2.4 sends this and nothing after it. */
const LOG_RECORD_V2_BYTES = 51;

/**
 * The high-frequency ripple the unfiltered gyro column carries, in the record's
 * own units, and the notch centre that stands for it.
 *
 * This board is synthetic and regular by design (see `logRecord`), but the two
 * columns roadmap 2.4 added are only meaningful if they differ from the ones
 * beside them: a demo whose filtered gyro were a copy of its unfiltered gyro
 * would make the Blackbox tab's new trace look like a decoder that had read the
 * same bytes twice. So the raw column carries a ripple and the filtered column
 * does not, and the notch reports the centre it is standing on.
 *
 * Which axes: the ripple is on x and y, so those two carry an engaged notch and
 * z carries `0` with nothing engaged — the two readings the app's notch panel
 * exists to keep apart. The centre creeps up with the ring's index rather than
 * sitting at a constant, because a column that never moves is a column nobody
 * can tell from a stuck one; it starts where this board's synthetic motor
 * starts and follows it, in the firmware's own `dyn_notch_min_hz` ..
 * `dyn_notch_max_hz` range (100 .. 500).
 */
const DEMO_RIPPLE = 30;
const DEMO_NOTCH_START_HZ = 200;

/**
 * How many records each ring holds, in `LogSource` order: fast, long, flash.
 *
 * These are the firmware's numbers, not this board's invention. This board is a
 * stand-in, and the app prints the firmware's geometry in the sentence directly
 * above the picker these counts answer — "the fast ring in RAM, 250 Hz for about
 * 1.5 s", "the long ring, 25 Hz for about 15 s, survives a reset", "the F405's
 * four 128 KB sectors hold 5 040 records" — and again in the Blackbox panel's
 * own note. Until 2026-10-02 this array said 512, 4096 and 2048 — numbers that
 * were never a ring this firmware has, and that made the app contradict itself
 * inside one panel, a line apart.
 *
 * Until the same day the durations were wrong by the same factor, which is the
 * part a person would notice: 512 records at 250 Hz was 2.0 s where the
 * sentence above said about 1.5 s, so a demo board was not a faithful stand-in
 * for a board, and a person comparing the two would find that neither of them
 * matched what they had just read.
 *
 * 384 is `AK_LOG_CAPACITY` (`firmware/src/core/flight/ak_log.h`), the ring the
 * two RAM logs share. 5 040 is the flash ring's derived capacity — four 128 KB
 * sectors at 104-byte slots. It was 8 736 at 60-byte slots until roadmap 2.4
 * appended the filtering columns to the record, and 6 552 at 80-byte slots
 * until roadmap 4.1 appended the controller's, and 5 460 at 96-byte slots until
 * roadmap 6.3 appended the supervisor and the shadow, which is the same kind of drift
 * this comment is about and the reason both numbers come from the firmware's
 * own sources by a flash-capacity check (not in this repository). That check fails when this
 * array stops agreeing with them, so a slot that grows or a sector that changes
 * hands fails the drift check instead of quietly turning the demo board into a
 * different aircraft. Trap 229, one level down.
 */
const DEFAULT_LOG_COUNTS: readonly (number | null)[] = [384, 384, 5040];

/**
 * The interval between one ring's records and the next, in milliseconds, in the
 * same order — 250 Hz out of a 1 kHz loop (`AK_LOG_EVERY`), every tenth of
 * those (25 Hz), and every fifth of a second (`AK_FLASH_EVERY`), all three in
 * `firmware/src/core/main.c`.
 *
 * The timestamp is a column a person reads, so the counts were only half the
 * geometry this board was inventing: one synthetic record shape spaced at 20 ms
 * put 384 records of the *fast* ring across 7.7 s, in a table sitting under a
 * sentence that says the ring holds about 1.5 s. Each ring's records now add up
 * to the duration the app states for it — 384 x 4 ms, 384 x 40 ms, 5 040 x
 * 200 ms — and the flash-capacity check (not in this repository) derives all three from the loop period
 * and the decimation, so the arithmetic cannot drift apart from the prose.
 */
const LOG_RECORD_STEP_MS: readonly number[] = [4, 40, 200];

/**
 * Where this simulated board is standing: the same numbers `statusBody`
 * reports, named once so the GPS sensor body can report the same place. Two
 * panels of one app disagreeing about the aircraft's position would be the app
 * contradicting itself.
 */
const DEMO_LAT_E7 = 51.5e7;
const DEMO_LON_E7 = -0.12e7;

/** The fix type `statusBody` reports — a 3D fix. Named rather than repeated
 *  because `mission home set` is refused without one, and two copies of the
 *  number would let the status panel and the mission verb disagree about whether
 *  this aircraft knows where it is. */
const DEMO_FIX_TYPE = 3;

/** The BMI270's `WHO_AM_I`, which is what `ak_imu_bmi270.c` checks for. A
 *  plausible part number rather than a zero, because a demo that reported
 *  `whoami: 0` would be showing a board whose IMU did not identify itself. */
const DEMO_IMU_WHOAMI = 0x24;

/** The rate `main.c` samples the IMU at, which is the rate the console's own
 *  `imu ... samples` counter climbs at. */
const DEMO_IMU_HZ = 1000;

/** Standard sea-level pressure, which is the `reference` this board took when
 *  it powered up standing on a bench. */
const DEMO_BARO_SEA_PA = 101325;

/** A 4S bench pack and its thresholds, from `ak_flight.c`'s defaults. Kept in
 *  one place so `sensor info`, `preflight`, `motor telemetry`, `log get` and
 *  `calibrate vbat` all report the same 4S 16.40 V (4.10 V/cell) pack. */
const DEMO_BATTERY_CELLS = 4;
const DEMO_BATTERY_CELL_MV = 4100;
const DEMO_BATTERY_WARN_MV = 3500;
const DEMO_BATTERY_CRITICAL_MV = 3300;
/** The divider's ratio and what the pin behind it reads at rest (`1.491 V`
 *  behind an `11:1` divider for a `16.40 V` 4S pack). */
const DEMO_BATTERY_RATIO = 11;
const DEMO_BATTERY_PIN_MV = Math.round(
  (DEMO_BATTERY_CELLS * DEMO_BATTERY_CELL_MV) / DEMO_BATTERY_RATIO,
);

/**
 * The calibration this board's sessions are shaped like, from `main.c`.
 *
 * `AK_ACCEL_FACES` six, and a session that wants five hundred still samples at
 * the loop's kilohertz — half a second of real time. The receiver's is a frame
 * count rather than a sample count and arrives at the rate a handset sends
 * them, which is why it gets its own pair.
 *
 * These are the *shapes*, not the measurements: the numbers a finished session
 * reports are plausible stand-ins below, and the panel shows them as a reading
 * of the session rather than as a claim about an aircraft.
 */
const DEMO_CAL_FACES = 6;
const DEMO_CAL_SAMPLES = 500;
const DEMO_CAL_HZ = 1000;
const DEMO_CAL_RC_FRAMES = 50;
const DEMO_CAL_RC_HZ = 100;

/** What a finished session reports. Small biases and a scale near one, which is
 *  what a sensor on a bench actually looks like — a board reporting zeros would
 *  be showing a calibration that measured nothing. */
const DEMO_GYRO_BIAS = [1180, -760, 430];
const DEMO_RC_CENTRE = [1500, 12, -8, 4];
const DEMO_ACCEL_BIAS = [2100, -1400, 8900];
const DEMO_ACCEL_SCALE = [999300, 1000400, 998700];

/**
 * What this simulator claims, by default.
 *
 * `APPLIES_ON_WRITE | PARAM_INFO | PARAM_DEFAULT | GATES_ON_ARMED`, which is
 * exactly what `main.c` sets and for the same reason: it is a statement about
 * the build, not about the aircraft.
 *
 * **The gate bit was absent here until milestone 4, and its arrival is the
 * whole point of that milestone.** It used to be absent because a real board
 * did not set it either — `save` was armed-gated through `main.c`'s
 * `save_parameters` and `set` was not checked at all — so a simulator that
 * claimed it would have hidden the one limitation the app most needs to be able
 * to show. The firmware now consults `ak_proto_io_t.writable` on every write
 * route, so the bit is a true statement about the build and this board makes it.
 * What the app shows on a real board therefore changes with the firmware, which
 * is the correct behaviour and is why the limitation entry for it is a reading
 * of this word rather than a paragraph somebody has to remember to delete.
 *
 * The word is also this board's own statement about which commands it answers,
 * and this file holds itself to it: with the word absent (`features: null`) or
 * with a bit clear, that command falls through to the default case and is
 * answered `0x7F`, exactly as a firmware built without it does. A simulator that
 * answered them anyway would make the app's "old board" path untestable against
 * a real peer, which is the only way that path is worth testing.
 */
const DEMO_FEATURES =
  Feature.APPLIES_ON_WRITE |
  Feature.PARAM_INFO |
  Feature.PARAM_DEFAULT |
  Feature.GATES_ON_ARMED |
  Feature.RC_CHANNELS |
  Feature.SENSOR_INFO |
  Feature.OUTPUT_INFO |
  Feature.OUTPUT_TEST |
  Feature.LOG_STREAM |
  Feature.PREFLIGHT |
  Feature.CALIBRATE |
  Feature.MISSION |
  Feature.ARM_FLAGS |
  /**
   * Set **here and nowhere else in the tree**, and the difference is the point
   * rather than an inconsistency. This board is a simulation: it has no ESCs,
   * no signal wire and no capture port, so its motor speeds are numbers it
   * makes up. Every *firmware* board answers `NONE`, because none of them has
   * the capture half — which is why `docs/16-protocol.md` says no board in the
   * tree sets bit 13.
   *
   * The bit is set here so the one screen that draws a speed can be exercised
   * end to end, including against a peer that answers. A board claiming a
   * capability it cannot back would be the exact lie this app exists not to
   * tell; a demo board making up four numbers and saying so on the panel is
   * not, and the panel does say so.
   */
  Feature.MOTOR_TELEMETRY;

/**
 * A receiver frame every 20 ms, which is what CRSF and SBUS both do at their
 * usual rates. The counters below are derived from elapsed time against this
 * rather than incremented per poll: this board is polled at ten a second and
 * its receiver frames at fifty, and a counter that moved by one per *poll*
 * would tell a person their receiver was running at the polling rate.
 */
const DEMO_RC_FRAME_MS = 20;

/** The firmware's channel count (`AK_RC_CHANNELS` in `ak_types.h`). */
const DEMO_RC_CHANNELS = 8;

/**
 * What this board drives, from `AERIALKIT_F405/board.c`'s
 * `ak_board_output_shape`: TIM3 channels 1-4 as motors and TIM2 channels 1-2 as
 * servos. Four of one and two of the other, which is what the board this demo
 * stands in for has on its headers.
 *
 * **The demo table has no servo rows and this shape still says two servos, and
 * that is not a contradiction.** `output info` describes what the *board* is
 * doing, not what its parameter table contains: the pads exist, they are driven,
 * and their linkage sits at `ak_servo_trim_defaults` — nothing has moved it. The
 * demo table is a subset of the board's full parameter table; a real F405 serves
 * servo rows such as `servo1_trim_us` too. The two files disagree about the
 * table for a reason recorded against the table, and this one is the board's
 * own fact.
 */
const DEMO_OUTPUT_MOTORS = 4;
const DEMO_OUTPUT_SERVOS = 2;

/** Mix shapes matching `ak_mixer_for_airframe` in `firmware/src/core/flight/ak_mixer.c`,
 *  so preflight and status motor slots follow the board's `airframe` parameter. */
const DEMO_AIRFRAME_MIXES: Readonly<
  Record<number, { readonly name: string; readonly motors: number; readonly servos: number; readonly fixedWing: boolean }>
> = {
  0: { name: 'quad-x', motors: 4, servos: 0, fixedWing: false },
  1: { name: 'elevon-wing', motors: 2, servos: 2, fixedWing: true },
  2: { name: 'quad-x-1234', motors: 4, servos: 0, fixedWing: false },
  3: { name: 'quad-p', motors: 4, servos: 0, fixedWing: false },
  4: { name: 'y4', motors: 4, servos: 0, fixedWing: false },
  5: { name: 'vtail4', motors: 4, servos: 0, fixedWing: false },
  6: { name: 'tri', motors: 3, servos: 1, fixedWing: false },
  7: { name: 'elevon-wing-single', motors: 1, servos: 2, fixedWing: true },
};

/**
 * **Fourteen, and this is the one number in the file that is a stand-in for a
 * fact about somebody's aircraft.** A motor's electrical RPM is its mechanical
 * RPM times half its pole count, and the pole count is a property of the motor
 * bolted to the frame — the console's `dshot` command refuses to assume this
 * number and so does the protocol, which carries `poles` so the *board* states
 * it rather than the app inventing it.
 *
 * The demo board is a page with no aircraft behind it, so it has to pick
 * something, and it picks the number the console refuses to pick for a real
 * board. That asymmetry is the whole reason `motorPoles` is an option: with
 * `motorPoles: 0` this board behaves like a board that has been told nothing,
 * and every `RPM` flag goes clear.
 */
const DEMO_MOTOR_POLES = 14;

/** The speed the demo's motors swing around, in eRPM. Roughly a 1000 KV motor
 *  on 4S at half throttle, so the numbers look like something a person has
 *  seen rather than like a round number. */
const DEMO_MOTOR_ERPM = 180000;

/**
 * One line of the checklist, in the shape `preflight_build` produces.
 *
 * `detail` is the whole sentence **including the name**, because that is what
 * the wire carries and what the firmware's own console prints: `name` is the
 * stable key a view joins on and `detail` is what a person reads. Splitting the
 * two here would let a demo board serve a sentence the firmware's format does
 * not produce, and `tools/akproto_firmware_check.py` pins that format against
 * the real thing.
 */
export interface DemoPreflightLine {
  readonly name: string;
  readonly verdict: PreflightVerdict;
  readonly detail: string;
}

/**
 * `AK_SERVO_DEFAULT_TRAVEL_US`, and the trim and reverse
 * `ak_servo_trim_defaults` writes: zero and normal.
 */
const DEMO_SERVO_TRAVEL_US = 500;

/** `AK_PROTO_OUTPUT_TEST_MAX_MS` and `_MAX_PCT`. Read from the same place the
 *  app reads them, so the clamp this board applies and the label the app draws
 *  cannot disagree. */
const DEMO_OUTPUT_TEST_MAX_MS = OUTPUT_TEST_MAX_MS;
const DEMO_OUTPUT_TEST_MAX_PCT = OUTPUT_TEST_MAX_PCT;

/** The firmware's default calibration (`ak_rc_default_config`), which is what
 *  the demo board decodes against. A real board's may have been moved by
 *  `calibrate rc`; this one has not. */
const DEMO_RC_MIN = 172;
const DEMO_RC_MID = 992;
const DEMO_RC_MAX = 1811;
const DEMO_RC_DEADBAND = 0.02;
const DEMO_RC_ARM_THRESHOLD = 1300;
const DEMO_RC_MODE_THRESHOLD = 1300;

export class DemoBoard {
  private readonly parameters: DemoParameter[];
  /**
   * What `param default` restores, captured once at construction.
   *
   * A copy rather than reading `DemoParameter.default` at reset time, because
   * the two are not the same list: `default` is optional and a parameter that
   * does not state one defaults to *the value this board booted with*, which is
   * a fact about a moment that has passed by the time anybody asks. Reading
   * `parameters[i].value` in the handler would restore "the default" to
   * "whatever it is now", which is a reset that resets nothing — the exact
   * shape of bug this file's `default` field exists to avoid.
   */
  private readonly defaults: readonly string[];
  private readonly product: string;
  private readonly canSave: boolean;
  /** Not `readonly`: a ring goes on recording while a person reads it, and
   *  `setLogCount` is the only way to model that from a test. */
  private logCounts: (number | null)[];
  /** How long this board's records are: 91, or 87, 66 or 51 for a board from
   *  before the supervisor, the controller or the filtering fields. See `DemoBoardOptions.logRecordBytes`. */
  private readonly logRecordBytes: number;
  /** Indices this board will not give up, so `log get`'s refusal path — the one
   *  that carries no body — is reachable without a broken link. */
  private readonly logRefusals = new Set<number>();
  /** `null` is a real setting here: it makes this board answer a `hello` that
   *  ends before the capability word, which is what an old board sends. */
  private readonly features: number | null;
  private readonly fixedHash: number | null;
  private readonly receiver: 'crsf' | 'sbus' | null;
  /** Which topics this board has no sensor for. Absent means fitted. */
  private readonly sensors: Partial<Record<Sensor, boolean>>;
  /** What the firmware calls `can_stream`: whether this link can be pushed at. */
  private readonly canStream: boolean;
  /** When this board's receiver stopped framing, or `null` while it is. */
  private rcLostAtMs: number | null = null;
  /** The checklist the last index-zero request built, or `null` before the
   *  first walk. Not rebuilt per page: a walk reads one record, and a view that
   *  saw the count change halfway down would be looking at two checklists. */
  private preflightBuilt: readonly DemoPreflightLine[] | null = null;
  /** A test's checklist, in place of the one built from this board's state. */
  private readonly preflightOverride: readonly DemoPreflightLine[] | null;
  private readonly navigator: boolean;
  /** What this board hears from its ESCs, or null for a board with no
   *  telemetry path — which is every firmware board in the tree. */
  private readonly motors: readonly DemoMotorReading[] | null;
  /** True when `options.motors` was omitted, so default demo telemetry matches
   *  the active airframe's motor count instead of always reporting four. */
  private readonly motorsFollowAirframe: boolean;
  private readonly motorPoles: number;
  /** Whether a mission has been asked for and not stopped. **Not** whether one
   *  is flying — this board has no flight loop, which is the point. */
  private missionRequested = false;
  private missionsStarted = 0;
  private readonly missionsCancelled = 0;
  /**
   * The calibration session, in `main.c`'s `wire_cal` shape.
   *
   * `calVerb` starts at `NO_SESSION` rather than `STATUS`, and that is the whole
   * point of the sentinel: a fresh board's `status` reads "there is no session
   * here", not "there is a session and it is the status verb's". `calFaces`
   * outlives the six commands that fill it, because that is the state a wizard's
   * whole flow is built on.
   */
  private calVerb: number = CALIBRATE_NO_SESSION;
  private calActive = false;
  private calFace: number = CALIBRATE_NO_STEP;
  private calFaces = 0;
  private calStartedMs = 0;
  private calSamplesAtEnd = 0;
  private calOutcome: CalibrateStatus = CalibrateStatus.OK;
  private calResults: readonly number[] = [0, 0, 0, 0, 0, 0];
  private readonly decoder = new FrameDecoder();
  private readonly started = Date.now();

  /** Flight state as the wire numbers it: 0 disarmed, 1 armed. */
  private flightState = 0;
  private telemetryHz = 0;
  private nextTelemetryAt = 0;
  private logSource = 0;
  private changed = 0;

  /**
   * The running log stream, in the four fields the firmware keeps.
   *
   * `logStreamIndex` is the next index to send and `logStreamEnd` is one past
   * the last, so the two are equal when the range is spent — the same
   * exclusive-end convention `ak_proto.c` uses, and the reason a range that
   * ends is a `DONE` frame rather than a silence.
   *
   * `logStreamScheduledHz` is not the rate; it is the rate the *clock* was set
   * for, and the difference between the two is how a new request restarts the
   * interval. Without it, a client that asked for 50 Hz mid-stream would wait
   * out the remainder of a 5 Hz interval before its first frame, which reads
   * as a link that ignored it.
   */
  private logStreamSource = 0;
  private logStreamIndex = 0;
  private logStreamEnd = 0;
  private logStreamHz = 0;
  private logStreamScheduledHz = 0;
  private nextLogStreamAt = 0;

  /** The wire's output test, as `main.c`'s `wire_test_*` statics hold it: one
   *  output, one level, or nothing. There is no timer in this simulator — the
   *  firmware's job is to stop a hold nobody renewed, and a simulator with no
   *  control loop cannot model the *stopping* half of that honestly. What it
   *  models is the answering half, which is what the app's panel is built on:
   *  the gate, the clamp, the range check and the echo. A hold left running in
   *  a page is a page nobody is flying. */
  private heldOutput: { kind: number; index: number; levelPct: number } | null = null;

  readonly stats = { commands: 0, refused: 0, unknown: 0 };

  constructor(options: DemoBoardOptions = {}) {
    this.parameters = [...(options.parameters ?? [])];
    this.defaults = this.parameters.map((item) => item.default ?? item.value);
    this.product = options.product ?? 'aerialkit-demo';
    this.canSave = options.canSave ?? true;
    this.logCounts = [...(options.logCounts ?? DEFAULT_LOG_COUNTS)];
    this.logRecordBytes = options.logRecordBytes ?? LOG_RECORD_BYTES;
    // `=== undefined`, not `??`: `null` means "answer as a board that predates
    // the capability word", and a null-coalescing default would quietly turn
    // that back into a board that reports one.
    this.features = options.features === undefined ? DEMO_FEATURES : options.features;
    this.fixedHash = options.configHash ?? null;
    this.receiver = options.receiver === undefined ? 'crsf' : options.receiver;
    this.sensors = options.sensors ?? {};
    this.canStream = options.canStream ?? true;
    this.preflightOverride = options.preflight ?? null;
    this.navigator = options.navigator ?? true;
    // `undefined` and `null` are different answers here and the distinction is
    // the point: omitted means "the shipped demo reading", and `null` means
    // "this board has no telemetry path", which is what every real board says.
    this.motorsFollowAirframe = options.motors === undefined;
    this.motors =
      options.motors === undefined
        ? Array.from({ length: DEMO_OUTPUT_MOTORS }, () => ({}))
        : options.motors;
    this.motorPoles = options.motorPoles ?? DEMO_MOTOR_POLES;
  }

  /** The hash this board reports. Computed from the *live* table, as the
   *  firmware computes it: a `param set` moves it, which is what makes it a
   *  statement about the configuration rather than about the build. */
  get configHash(): number {
    return this.fixedHash ?? paramsHash(this.parameters.map((p) => ({ name: p.name, value: p.value })));
  }

  get isArmed(): boolean {
    return this.flightState === 1;
  }

  setArmed(armed: boolean): void {
    this.flightState = armed ? 1 : 0;
    // And it ends any hold, which is the firmware's own behaviour and not a
    // convenience here: `main.c`'s `proto_output_test` clears `wire_test_active`
    // on the armed refusal, because a hold that was legal when it started is
    // not legal if the aircraft armed while it ran. Without this the demo board
    // would keep driving an output on an armed aircraft — the one state the
    // whole gate exists to prevent — and no test could catch it, because the
    // next request would be refused anyway.
    this.heldOutput = null;
  }

  /** What the board last accepted a hold on, or `null` when nothing is held.
   *  Read by tests and by the armed switch above; the wire has no opcode that
   *  reports "an output is being held", which is why the app tracks it too. */
  get holding(): { readonly kind: number; readonly index: number; readonly levelPct: number } | null {
    return this.heldOutput;
  }

  /**
   * What this board holds for a row, or `null` for an index it does not have.
   *
   * A read accessor rather than a test reaching into `parameters`, because the
   * question a test asks — "did that write land, and did the reset move it
   * back" — is the same question `param get` answers over the wire, and it
   * should be answerable without building a frame. It is genuinely read-only:
   * a caller that wants to change a value has to send the command, which is
   * what keeps the protocol the only way in.
   */
  parameterValue(index: number): string | null {
    return this.parameters[index]?.value ?? null;
  }

  get parameterCount(): number {
    return this.parameters.length;
  }

  /** How many writes have landed since the last save. `hello` reports it, which
   *  is how a client knows there is something unsaved to lose. */
  get changedCount(): number {
    return this.changed;
  }

  /** Bytes to send back, if the board has anything to say. */
  feed(chunk: Uint8Array): Uint8Array | null {
    const { frames } = this.decoder.push(chunk);
    let out: Uint8Array | null = null;
    for (const frame of frames) {
      const reply = this.answer(frame);
      if (reply === null) continue;
      out = out === null ? reply : concat(out, reply);
    }
    return out;
  }

  /**
   * Whatever this board has to push, if anything is due.
   *
   * Two streams can be running at once — telemetry and a log range — and both
   * are due on their own clocks, so the answer is one buffer that may hold
   * frames of both. `feed` concatenates its replies for the same reason: the
   * transport hands bytes to a decoder, and a decoder does not care where one
   * frame ends and the next begins.
   *
   * A rate of zero means never, which is the same convention the firmware's
   * driver loop uses.
   */
  poll(nowMs: number): Uint8Array | null {
    let out: Uint8Array | null = null;

    if (this.telemetryHz !== 0 && nowMs >= this.nextTelemetryAt) {
      this.nextTelemetryAt = nowMs + Math.round(1000 / this.telemetryHz);
      out = buildFrame(Command.TELEMETRY, this.telemetryBody_(nowMs - this.started));
    }

    if (this.logStreamHz === 0) {
      this.logStreamScheduledHz = 0;
      return out;
    }
    if (this.logStreamHz !== this.logStreamScheduledHz) {
      this.nextLogStreamAt = nowMs; // a new rate starts now, not at the old interval
    }
    if (nowMs >= this.nextLogStreamAt) {
      const rate = this.logStreamHz;
      const frame = this.logStreamFrame_();
      out = out === null ? frame : concat(out, frame);
      this.nextLogStreamAt = nowMs + Math.round(1000 / rate);
      this.logStreamScheduledHz = rate;
    }
    return out;
  }

  /**
   * One frame of the stream, and it advances the range by one index.
   *
   * The command byte carries **no response bit**, which is the whole mechanism
   * by which a client tells a pushed frame from the answer to something it
   * asked: nothing requested this. It is the same rule telemetry's frames
   * follow, and a client that stripped the bit and correlated anyway would wait
   * for a reply to a command it never sent.
   *
   * A range that has run out is a frame carrying `DONE` rather than a silence,
   * because a stream that stopped without saying so looks exactly like a link
   * that died. A record this board will not give up is a `HOLE` naming its own
   * index — never a skipped index, which would silently renumber every record
   * after it.
   */
  private logStreamFrame_(): Uint8Array {
    const source = this.logStreamSource;
    const index = this.logStreamIndex;
    const at = (status: LogStreamStatus, withRecord: boolean): Uint8Array => {
      const record = withRecord ? this.logRecord(index, source) : new Uint8Array(0);
      const body = new Uint8Array(4 + record.length);
      body[0] = status;
      body[1] = source;
      body[2] = index & 0xff;
      body[3] = (index >> 8) & 0xff;
      body.set(record, 4);
      return buildFrame(Command.LOG_STREAM, body);
    };

    if (index >= this.logStreamEnd) {
      // Emitting this is what ends the stream. The index in the frame is the
      // one that was *not* sent, which is the range's end rather than a record.
      this.logStreamHz = 0;
      return at(LogStreamStatus.DONE, false);
    }
    this.logStreamIndex = index + 1;
    if (this.logRefusals.has(index)) return at(LogStreamStatus.HOLE, false);
    return at(LogStreamStatus.RECORD, true);
  }

  /**
   * The pushed frame: a status body with an uptime in front of it, which is
   * what `ak_proto_telemetry_frame()` builds (ak_proto.c:145). The command byte
   * carries *no* response bit, because nothing asked for this frame — that is
   * the whole mechanism by which a client tells a stream from its own replies.
   */
  private telemetryBody_(uptimeMs: number): Uint8Array {
    const body = this.statusBody(uptimeMs);
    const out = new Uint8Array(4 + body.length);
    new DataView(out.buffer).setInt32(0, Math.round(uptimeMs), true);
    out.set(body, 4);
    return out;
  }

  private answer(frame: Frame): Uint8Array | null {
    // A request carries the bare command and a reply carries it with the top
    // bit set. A board does not answer a reply.
    if (isResponse(frame.command)) return null;

    const command = (frame.command & 0x7f) as Command;
    this.stats.commands++;

    switch (command) {
      case Command.HELLO:
        return this.reply(command, this.helloBody());
      case Command.PARAM_GET:
        return this.reply(command, this.paramGetBody(frame.payload));
      case Command.PARAM_SET:
        return this.reply(command, this.paramSetBody(frame.payload));
      case Command.PARAM_SAVE:
        return this.reply(command, this.paramSaveBody());
      case Command.STATUS:
        return this.reply(command, this.statusBody(Date.now() - this.started));
      case Command.LOG_INFO:
        return this.reply(command, this.logInfoBody());
      case Command.LOG_GET:
        return this.reply(command, this.logGetBody(frame.payload));
      case Command.LOG_SOURCE:
        return this.reply(command, this.logSourceBody(frame.payload));
      case Command.TELEMETRY:
        return this.reply(command, this.telemetryBody(frame.payload));
      case Command.PARAM_INFO:
        if (!this.has(Feature.PARAM_INFO)) break;
        return this.reply(command, this.paramInfoBody(frame.payload));
      case Command.PARAM_HELP:
        if (!this.has(Feature.PARAM_INFO)) break;
        return this.reply(command, this.paramHelpBody(frame.payload));
      case Command.PARAM_DEFAULT:
        if (!this.has(Feature.PARAM_DEFAULT)) break;
        return this.reply(command, this.paramDefaultBody(frame.payload));
      case Command.RC_CHANNELS:
        if (!this.has(Feature.RC_CHANNELS)) break;
        return this.reply(command, this.rcBody());
      case Command.MOTOR_TELEMETRY:
        if (!this.has(Feature.MOTOR_TELEMETRY)) break;
        return this.reply(command, this.motorTelemetryBody());
      case Command.SENSOR_INFO:
        if (!this.has(Feature.SENSOR_INFO)) break;
        return this.reply(command, this.sensorBody(frame.payload));
      case Command.OUTPUT_INFO:
        if (!this.has(Feature.OUTPUT_INFO)) break;
        return this.reply(command, this.outputInfoBody());
      case Command.OUTPUT_TEST:
        if (!this.has(Feature.OUTPUT_TEST)) break;
        return this.reply(command, this.outputTestBody(frame.payload));
      case Command.LOG_STREAM:
        if (!this.has(Feature.LOG_STREAM)) break;
        return this.reply(command, this.logStreamBody(frame.payload));
      case Command.PREFLIGHT:
        if (!this.has(Feature.PREFLIGHT)) break;
        return this.reply(command, this.preflightBody(frame.payload));
      case Command.CALIBRATE:
        if (!this.has(Feature.CALIBRATE)) break;
        return this.reply(command, this.calibrateBody(frame.payload));
      case Command.MISSION:
        if (!this.has(Feature.MISSION)) break;
        return this.reply(command, this.missionBody(frame.payload));
      default:
        break;
    }

    // The firmware's `default:` case, and the reason it is worth modelling
    // rather than returning nothing: a board that does not implement a command
    // still *answers*. The reply carries this board's one byte, correlated to
    // the request's own command byte, so an old board costs a client one round
    // trip and produces a sentence. Returning null here would instead model a
    // two-second timeout — a different failure with a different cause, and the
    // one the app would then have to guess about.
    this.stats.unknown++;
    return this.reply(command, new Uint8Array([UNKNOWN_COMMAND]));
  }

  /** Whether this board's capability word covers a feature. `null` — a board
   *  that predates the word — covers nothing, which is what makes it the "old
   *  firmware" peer rather than a board with a word and no bits. */
  private has(feature: Feature): boolean {
    return this.features !== null && (this.features & feature) !== 0;
  }

  private reply(command: Command, payload: Uint8Array): Uint8Array {
    // The response bit is the whole correlation scheme, so it is set in one
    // place and never by a caller.
    return buildFrame(command | 0x80, payload);
  }

  // ---- bodies -------------------------------------------------------------

  private helloBody(): Uint8Array {
    // version, product, count, changed — the order and the *types* the firmware
    // writes (ak_proto.c:188). The count is a u16 and the changed count is a
    // NUL-terminated string, because the firmware formats it with
    // ak_format_uint rather than storing it as a number. Writing it as two raw
    // bytes here would produce a reply the firmware never sends and a parser
    // that reads the wrong thing — which is what happened the first time.
    const name = cstring(this.product);
    const changed = cstring(String(this.changed));
    // The capability word and the hash are appended *after* `changed`, never
    // interleaved — the same layout ak_proto.c writes, and the reason the
    // firmware could add them without moving AK_PROTO_VERSION.
    const tail = this.features === null ? 0 : 8;
    const out = new Uint8Array(1 + name.length + 2 + changed.length + tail);
    out[0] = 1;
    out.set(name, 1);
    const at = 1 + name.length;
    out[at] = this.parameters.length & 0xff;
    out[at + 1] = (this.parameters.length >> 8) & 0xff;
    out.set(changed, at + 2);
    if (this.features === null) {
      // A board that predates the field: the reply ends here, and the app must
      // report `null` — "this firmware predates the capability word" — rather
      // than zero, which would be the different claim "no capabilities".
      return out;
    }
    const end = at + 2 + changed.length;
    writeU32le(out, end, this.features);
    writeU32le(out, end + 4, this.configHash);
    return out;
  }

  private paramGetBody(args: Uint8Array): Uint8Array {
    const index = args.length >= 1 ? args[0]! : 0xff;
    const item = this.parameters[index];
    if (item === undefined) return new Uint8Array([1]);
    return concat(concat(new Uint8Array([0]), cstring(item.name)), cstring(item.value));
  }

  /**
   * The armed refusal, or `null` when this board may be written to.
   *
   * **Conditional on the capability bit, and that is the file's own rule rather
   * than a convenience.** A board's gate is a fact about the build, and
   * `GATES_ON_ARMED` is that build's statement of it — so a simulator asked to
   * model a board that does not report the bit has to model a board without the
   * gate, or the app's "this board does not guard its writes" path becomes
   * untestable against a real peer. The alternative is a demo board that
   * guards unconditionally and a limitation entry nothing can produce, which is
   * a reading with only one possible value.
   *
   * It is checked before the index on every route, because that ordering is a
   * decision about a person rather than about the protocol: a client told "no
   * such parameter" while armed would reasonably conclude that naming a real
   * one would have worked.
   */
  private armedRefusal(): Uint8Array | null {
    if (!this.has(Feature.GATES_ON_ARMED) || !this.isArmed) return null;
    this.stats.refused++;
    return refusal(SetStatus.REFUSED_ARMED, 'refused: the aircraft is armed');
  }

  private paramSetBody(args: Uint8Array): Uint8Array {
    const armed = this.armedRefusal();
    if (armed !== null) return armed;

    if (args.length < 2 || args[0]! >= this.parameters.length) {
      this.stats.refused++;
      return refusal(SetStatus.NO_SUCH_PARAMETER, 'no such parameter');
    }

    const index = args[0]!;
    const item = this.parameters[index]!;
    const text = new TextDecoder().decode(args.subarray(1));

    // The armed check is above, in `armedRefusal()`, and it used to live here.
    // Until milestone 4 it was *ahead* of the firmware rather than with it — the
    // comment in this spot said so, because `ak_proto.c` checked the parameter
    // index and not the flight state, and only the save path was gated. The
    // firmware now consults `ak_proto_io_t.writable` at the moment of every
    // request and `main.c` wires it to `ak_flight_config_writable()`, so this is
    // the same rule in both places rather than a simulator modelling the
    // firmware as it ought to be.
    //
    // It remains unreachable through the app: the session refuses a write on the
    // near side while the aircraft is armed or its state is unknown, so these
    // bytes never arrive from a click. It is reachable from a test, which is
    // what makes this board the peer that proves the far-side gate exists — that
    // a client-side refusal is not the only thing standing between an armed
    // aircraft and a write.
    const problem = check(item, text);
    if (problem !== null) {
      this.stats.refused++;
      return refusal(SetStatus.VALUE_REFUSED, problem);
    }

    this.parameters[index] = { ...item, value: format(item, text) };
    this.changed++;
    return refusal(SetStatus.OK, '');
  }

  private paramSaveBody(): Uint8Array {
    const armed = this.armedRefusal();
    if (armed !== null) return armed;
    if (!this.canSave) return new Uint8Array([SetStatus.NOWHERE_TO_SAVE]);
    this.changed = 0;
    return new Uint8Array([SetStatus.OK]);
  }

  /**
   * Put parameters back to the values this build started with.
   *
   * `mode` 1 is one row, named by the index that follows; 2 is the whole table.
   * **A bare request is refused**, and that is the one design decision in this
   * handler worth defending: an empty frame is what a truncated one looks like,
   * and "the frame lost its payload" must not be the same bytes as "wipe every
   * parameter". There is no default in the other direction either — mode 0 is
   * not "all", it is a request that named nothing.
   *
   * The order is the firmware's: the gate, then what was asked, then the
   * argument. Checking the index before the mode would answer "no such
   * parameter" to a frame that never named a parameter.
   */
  private paramDefaultBody(args: Uint8Array): Uint8Array {
    const armed = this.armedRefusal();
    if (armed !== null) return armed;
    if (args.length < 1) {
      this.stats.refused++;
      return refusal(SetStatus.VALUE_REFUSED, 'name what to reset: 1 <index>, or 2 for all');
    }

    const mode = args[0]!;
    if (mode === 1) {
      if (args.length < 2 || args[1]! >= this.parameters.length) {
        this.stats.refused++;
        return refusal(SetStatus.NO_SUCH_PARAMETER, 'no such parameter');
      }
      const index = args[1]!;
      this.parameters[index] = { ...this.parameters[index]!, value: this.defaults[index]! };
      this.changed++;
      return refusal(SetStatus.OK, '');
    }
    if (mode === 2) {
      for (let i = 0; i < this.parameters.length; i++) {
        this.parameters[i] = { ...this.parameters[i]!, value: this.defaults[i]! };
      }
      this.changed++;
      return refusal(SetStatus.OK, '');
    }
    this.stats.refused++;
    return refusal(SetStatus.VALUE_REFUSED, 'mode is 1 (one) or 2 (all)');
  }

  /**
   * One page of this board's description of its own table.
   *
   * Built by measuring an entry before writing it, exactly as `ak_proto.c` does,
   * so a page that runs out of room stops *between* entries and reports how many
   * it wrote. Appending and hoping would cut an entry in half — and half an
   * entry reads as the next entry's bytes, which is a right value against a
   * wrong name.
   */
  private paramInfoBody(args: Uint8Array): Uint8Array {
    if (args.length < 1) {
      // The request named no index. A page built from an assumed zero would be
      // indistinguishable from a complete table, so the protocol answers this
      // shape with one byte and no header, and this is it.
      return new Uint8Array([InfoStatus.NO_INDEX]);
    }

    const first = args[0]!;
    const entries: Uint8Array[] = [];
    let size = 3; // status, first, carried
    let status: InfoStatus = InfoStatus.OK;

    for (let index = first; index < this.parameters.length; index++) {
      const entry = infoEntry(this.parameters[index]!);
      if (size + entry.length > MAX_PAYLOAD) {
        // A page that ran out of room is fine. A *single* entry that cannot fit
        // one frame is a different answer and has to be said out loud: a client
        // that reads `carried == 0` as "the end" would stop early and never
        // learn the entry exists, and one that re-asks from the same index would
        // ask forever. There is no third answer, because an entry cannot be
        // split.
        if (entries.length === 0) status = InfoStatus.TOO_BIG;
        break;
      }
      entries.push(entry);
      size += entry.length;
    }

    return concatAll([new Uint8Array([status, first, entries.length]), ...entries]);
  }

  /**
   * One slice of a row's help text, walked by byte offset.
   *
   * Walked rather than paged, which is what makes "the text was longer than one
   * frame" an ordinary case rather than a failure: the client is done when it
   * has `total` bytes, and an offset past the end is an empty tail.
   */
  private paramHelpBody(args: Uint8Array): Uint8Array {
    if (args.length < 3 || args[0]! >= this.parameters.length) {
      // As the firmware does: a request this shape cannot be answered is
      // refused with a status, not answered as an empty string. Empty and
      // absent are different facts and the app renders them differently.
      return new Uint8Array([1]);
    }
    const index = args[0]!;
    const bytes = new TextEncoder().encode(this.parameters[index]!.help ?? '');
    const total = bytes.length;

    let offset = args[1]! | (args[2]! << 8);
    if (offset > total) offset = total;

    // Seven header bytes, so the room for text is what the header does not use.
    const room = MAX_PAYLOAD - 7;
    let part = total - offset;
    if (part > room) part = room;
    if (part > 0xff) part = 0xff;

    return concatAll([
      new Uint8Array([
        0,
        index,
        offset & 0xff,
        (offset >> 8) & 0xff,
        total & 0xff,
        (total >> 8) & 0xff,
        part,
      ]),
      bytes.subarray(offset, offset + part),
    ]);
  }

  /**
   * The receiver, as this board sees it.
   *
   * **This function is standing in for the firmware, not for the app**, and the
   * difference matters for what it is allowed to do. It decodes the sticks from
   * its own raw counts against its own calibration — which is exactly what
   * `ak_rc_decode()` does in `ak_rc_receiver.c` and exactly what the *app* is
   * forbidden to do. A client that recomputed the sticks would be a second
   * implementation of the firmware's `centred()` in another language, and the
   * two would disagree at the deadband edge with the screen and the airframe
   * each believing its own. `mirrorCentred` below exists here for that reason
   * and this file states so; nothing under `src/session` or `src/ui` calls it.
   *
   * The board is *disarmed* on boot like every other part of this simulator,
   * and its arm channel follows its own flight state rather than being an
   * independent knob. A demo that could show the switch high while reporting
   * disarmed would be modelling a state the firmware does not sit in.
   */
  /**
   * What this board can hear from its ESCs.
   *
   * **The three answers the wire defines, and this board can produce all
   * three**, which is the same argument `rcBody`'s two cases make:
   *
   *  - `motors: null` → one byte, `NONE`. The shape of *every firmware board in
   *    this tree*, because none has a capture port.
   *  - a list with `heard: false` on an entry → the board has the path and has
   *    never heard that ESC. Its flags byte is zero and every number after it is
   *    zero too, and the difference between that and a motor at rest is the
   *    whole reason the `MEASURED` flag exists.
   *  - a heard motor → a reading, in which a zero is a zero.
   *
   * The speeds are synthetic and rise and fall together the way four motors on
   * one throttle do, with a little stagger so the four numbers are legibly four
   * numbers rather than one repeated. **Nothing here computes RPM.** The board
   * states its pole count and the mechanical speed that follows from it, which
   * is exactly the division the app is not allowed to do — see
   * `MotorTelemetryState`.
   */
  private motorTelemetryBody(): Uint8Array {
    if (this.motors === null) {
      return new Uint8Array([MotorStatus.NONE]);
    }

    const activeCap = this.motorsFollowAirframe
      ? DEMO_AIRFRAME_MIXES[this.airframeIndex()]!.motors
      : this.motors.length;
    const count = Math.min(this.motors.length, activeCap, MOTOR_MAX);
    const out = new Uint8Array(3 + count * MOTOR_ENTRY_BYTES);
    let at = 0;
    out[at++] = MotorStatus.OK;
    out[at++] = count;
    // Zero means "this board does not know its pole count", and then no motor
    // can carry the RPM flag. Written before the loop rather than inside it,
    // because it is one fact about the aircraft and not one per ESC.
    out[at++] = this.motorPoles;

    const since = Date.now() - this.started;
    for (let index = 0; index < count; index++) {
      const reading = this.motors[index]!;
      if (reading.heard === false) {
        // Flags clear and every field zero, which is what the firmware writes
        // for an ESC it has never heard: `memset` and nothing else.
        at += MOTOR_ENTRY_BYTES;
        continue;
      }

      // A slow common rise and fall, plus a per-motor offset so the four are
      // distinguishable at a glance.
      const phase = since / 2000;
      const swing = Math.sin(phase + index * 0.35);
      const erpm = reading.erpm ?? Math.max(0, Math.round(DEMO_MOTOR_ERPM * (0.35 + 0.3 * swing)));
      const temperature = reading.temperature ?? 31 + index * 3;
      const maxTemperature = reading.maxTemperature ?? temperature + 4;
      const millivolts = reading.millivolts ?? DEMO_BATTERY_CELLS * DEMO_BATTERY_CELL_MV;
      const milliamps = reading.milliamps ?? Math.round(4_200 + 3_600 * swing);
      const packets = reading.packets ?? 250 + index;
      const invalid = reading.invalid ?? (index === 2 ? 3 : 0);

      let flags = MotorFlag.MEASURED | MotorFlag.TEMPERATURE | MotorFlag.VOLTAGE | MotorFlag.CURRENT;
      flags |= this.motorPoles === 0 ? 0 : MotorFlag.RPM;

      out[at++] = flags;
      writeU32le(out, at, erpm);
      at += 4;
      // `erpm / (poles / 2)`: mechanical RPM from electrical, by the one
      // arithmetic the board is allowed to do because the board is the only
      // party that knows the pole count.
      writeU32le(out, at, this.motorPoles === 0 ? 0 : Math.round((erpm * 2) / this.motorPoles));
      at += 4;
      out[at++] = temperature;
      out[at++] = maxTemperature;
      out[at++] = millivolts & 0xff;
      out[at++] = (millivolts >> 8) & 0xff;
      out[at++] = milliamps & 0xff;
      out[at++] = (milliamps >> 8) & 0xff;
      out[at++] = packets & 0xff;
      out[at++] = (packets >> 8) & 0xff;
      out[at++] = invalid & 0xff;
      out[at++] = (invalid >> 8) & 0xff;
    }

    return out;
  }

  private rcBody(): Uint8Array {
    if (this.receiver === null) {
      // One byte and nothing after it: this board has no receiver port. Every
      // field the other reply carries would be a claim about hardware this
      // board does not have, and a frame of zeros would read as a receiver with
      // a dead link — a different fault with a different fix.
      return new Uint8Array([RcStatus.NONE]);
    }

    const frames = this.rcFrames();
    const out = new Uint8Array(4 + DEMO_RC_CHANNELS * 2 + 8 + 1 + 28);
    let at = 0;

    if (this.rcLostAtMs !== null) {
      // A receiver that has stopped framing. The sticks stay zero and the
      // DECODED bit stays clear, which is the whole point of that bit: an
      // all-zero stick reading from a board that has no idea where the sticks
      // are is not the same byte sequence's meaning as a handset sitting
      // centred, and only the flag can tell a person which one they have.
      out[at++] = RcStatus.OK;
      out[at++] = 0;
      out[at++] = this.receiver === 'crsf' ? 0 : 1;
      out[at++] = DEMO_RC_CHANNELS;
      at += DEMO_RC_CHANNELS * 2;
      at += 8;
      out[at++] = 0;
      this.writeRcCounters(out, at, frames);
      return out;
    }

    const raw = this.rcRawCounts(frames);
    const flags =
      RcFlag.LINK |
      RcFlag.DECODED |
      (this.receiver === 'crsf' ? RcFlag.TELEMETRY : 0) |
      (this.receiver === 'sbus' ? RcFlag.NO_INVERTER : 0);

    out[at++] = RcStatus.OK;
    out[at++] = flags;
    out[at++] = this.receiver === 'crsf' ? 0 : 1;
    out[at++] = DEMO_RC_CHANNELS;
    for (const count of raw) {
      out[at++] = count & 0xff;
      out[at++] = (count >> 8) & 0xff;
    }

    const decoded = this.rcDecoded(raw);
    for (const value of decoded.sticks) {
      // Per-mille, and the sign is why this is a signed write rather than a
      // magnitude and a direction. The firmware multiplies by 1000 and casts;
      // a value of -1000 has to survive as one.
      const scaled = Math.round(value * 1000);
      out[at++] = scaled & 0xff;
      out[at++] = (scaled >> 8) & 0xff;
    }

    let switches = 0;
    if (decoded.armRequest) switches |= RcSwitch.ARM_ON;
    if (decoded.angleMode) switches |= RcSwitch.ANGLE;
    out[at++] = switches;
    this.writeRcCounters(out, at, frames);
    return out;
  }

  /**
   * The seven counters, in the firmware's own order and at the offset the
   * header and channels left off at.
   *
   * Written one call each rather than as a run of zero bytes, so that the
   * sequence here can be read against `case AK_PROTO_CMD_RC_CHANNELS` in
   * `ak_proto.c` line by line. A single `at += 20` would be one byte short of
   * the five counters it stood for and would silently write off the end of a
   * `Uint8Array`, which is the kind of defect that shows up as a client reading
   * one field too far rather than as a failure.
   */
  private writeRcCounters(out: Uint8Array, at: number, frames: number): void {
    const bytes = frames * (this.receiver === 'crsf' ? 26 : 25);
    const counters = [
      bytes,
      frames,
      0, // crc errors: a simulated receiver's frames are all well-formed
      0, // rejected
      0, // lost, SBUS only
      0, // failsafe frames, SBUS only
      0, // dropped by the UART's receive buffer, which this board does not have
    ];
    for (const value of counters) {
      writeU32le(out, at, value);
      at += 4;
    }
  }

  /** Frames this board's receiver has delivered, from elapsed time rather than
   *  from how often it has been asked. Frozen at the moment it stopped. */
  private rcFrames(): number {
    const since = (this.rcLostAtMs ?? Date.now()) - this.started;
    return Math.max(0, Math.floor(since / DEMO_RC_FRAME_MS));
  }

  /**
   * The counts a receiver would be sending, as a function of time.
   *
   * Synthetic and regular on purpose, like the log records: a sweep a person
   * can see move, in the count range CRSF and SBUS actually use (172..1811 with
   * 992 in the middle, which is what the flight core is calibrated for). Throttle
   * sits at the bottom because a throttle stick at rest is at the bottom, and
   * the arm channel follows this board's own flight state.
   */
  private rcRawCounts(frames: number): number[] {
    const phase = frames / 50; // one sweep every few seconds
    const swing = 420;
    const raw = new Array<number>(DEMO_RC_CHANNELS).fill(DEMO_RC_MID);
    raw[0] = Math.round(DEMO_RC_MID + Math.sin(phase) * swing);
    raw[1] = Math.round(DEMO_RC_MID + Math.cos(phase) * swing);
    raw[2] = DEMO_RC_MIN; // throttle, at the bottom
    raw[3] = Math.round(DEMO_RC_MID + Math.sin(phase / 3) * swing);
    raw[4] = DEMO_RC_MIN; // mode channel low: rate mode, not angle
    raw[5] = this.isArmed ? DEMO_RC_MAX : DEMO_RC_MIN; // the arm channel
    return raw;
  }

  /** What this board's own decoder makes of those counts. */
  private rcDecoded(raw: readonly number[]): {
    sticks: readonly number[];
    armRequest: boolean;
    angleMode: boolean;
  } {
    const sticks = [
      mirrorCentred(raw[0]!, DEMO_RC_DEADBAND),
      mirrorCentred(raw[1]!, DEMO_RC_DEADBAND),
      mirrorCentred(raw[3]!, DEMO_RC_DEADBAND),
      // Throttle is bottom-to-top, not centre-out, and the firmware maps it
      // against min..max rather than mid..max. Getting this wrong is the
      // difference between "the throttle bar is at zero" and "the throttle bar
      // is at halfway" on a board nobody has touched.
      clamp01((raw[2]! - DEMO_RC_MIN) / (DEMO_RC_MAX - DEMO_RC_MIN)),
    ];
    return {
      sticks,
      armRequest: raw[5]! > DEMO_RC_ARM_THRESHOLD,
      angleMode: raw[4]! > DEMO_RC_MODE_THRESHOLD,
    };
  }

  /**
   * Stop or resume this board's receiver framing.
   *
   * Off is a receiver that is powered but not heard — the state a person is in
   * when they have bound the wrong model or left the transmitter off, and the
   * one where "all zeros" and "centred" must not look alike on screen.
   */
  setReceiverAlive(alive: boolean): void {
    this.rcLostAtMs = alive ? null : Date.now();
  }

  /**
   * How many records one of this board's rings holds — or, with `null`, that it
   * does not have that ring at all.
   *
   * Set rather than fixed, because a ring is still recording while a person
   * reads it: a reader that took the count once and never asked again would
   * report a log that had grown as a log that had not. Null and zero are kept
   * apart here for the same reason they are on the wire.
   */
  setLogCount(source: number, count: number | null): void {
    this.logCounts[source] = count;
  }

  /**
   * Refuse these record indices, as a board whose ring has a bad sector does.
   *
   * `log get` answers a refusal with a status byte and no body — the reply is
   * *shorter*, not absent — so this is the only way to exercise the path that
   * has no record in it. Not a broken link: the board is answering, and the
   * answer is "no".
   */
  setLogRefusals(indices: readonly number[]): void {
    this.logRefusals.clear();
    for (const index of indices) this.logRefusals.add(index);
  }

  /**
   * One sensor's body, or the two-or-three-byte answer that stands in its place.
   *
   * **Three answers, and this method produces all three**, because a simulator
   * that only ever produced the third would leave the app's two other paths
   * tested against nothing but hand-built fixtures:
   *
   *  - a topic this app has no name for, or one past the five — `NO_SUCH, topic`
   *    and three bytes, which is what a firmware that never heard of the topic
   *    says;
   *  - a topic this board genuinely does not have — `OK, topic, present: 0` and
   *    still nothing after it. `sensors: { gps: false }` is how a test asks for
   *    it, and it is the case the whole opcode is shaped around: an absent
   *    sensor carries *no body*, so that "not fitted" and "fitted and reading
   *    zero" cannot be the same bytes;
   *  - the reading.
   *
   * The counters are derived from elapsed time rather than incremented per
   * poll, exactly as the receiver's are and for the same reason: this board is
   * polled at whatever rate the app polls at, and a counter that moved by one
   * per poll would tell a person their IMU was running at the UI's refresh rate.
   */
  private sensorBody(payload: Uint8Array): Uint8Array {
    const topic = payload.length > 0 ? payload[0]! : 0xff;
    const seconds = (Date.now() - this.started) / 1000;

    // A topic this board has no sensor for, in the firmware's own terms. The
    // firmware refuses a topic outside its enum *and* a device with no driver
    // for a topic it does answer — the first is a fact about the build and
    // arrives here, and `present: 0` below is the second. The comparison is the
    // firmware's own (`topic >= AK_PROTO_SENSOR_TOPICS`), which is why this is
    // a range check and not a membership test: a *hole* in the middle of the
    // numbering would be a topic the build claims and has no body for.
    const known = topic < SENSOR_TOPICS;
    if (!known) return new Uint8Array([SensorStatus.NO_SUCH, topic & 0xff, 0]);

    if (this.sensors[topic as Sensor] === false) {
      return new Uint8Array([SensorStatus.OK, topic & 0xff, 0]);
    }

    const body = new Body();
    switch (topic) {
      case Sensor.IMU:
        body.name('icm42688p');
        body.u8(0); // no absence: this board's IMU came up
        body.u8(DEMO_IMU_WHOAMI);
        // Per-mille of g, and standing still is one g on z. A little wobble so
        // the tab shows something moving that is not a lie about the aircraft:
        // this board is on a bench and being nudged.
        body.i16(Math.round(Math.sin(seconds) * 12));
        body.i16(Math.round(Math.cos(seconds * 1.3) * 12));
        body.i16(1000);
        for (let axis = 0; axis < 3; axis++) {
          body.i16(Math.round(Math.sin(seconds * (0.7 + axis * 0.2)) * 4));
        }
        // Alignment and bias at zero: this board has never been calibrated and
        // every `align_*_deg` is zero, which is what the demo table says too.
        for (let i = 0; i < 6; i++) body.i16(0);
        body.u32(Math.round(seconds * DEMO_IMU_HZ));
        body.u32(0);
        break;
      case Sensor.BARO:
        body.name('bmp388');
        body.i32(Math.round(DEMO_BARO_SEA_PA + Math.sin(seconds / 20) * 40));
        body.i16(2150); // 21.50 C, the bench temperature
        body.u8(1);
        body.i32(DEMO_BARO_SEA_PA);
        body.i32(Math.round(Math.sin(seconds / 20) * 34));
        body.u8(0); // no GPS reference: this board is not flying
        body.i32(Math.round(Math.sin(seconds / 20) * 34));
        body.u32(Math.round(seconds * 25));
        body.u32(0);
        body.u32(0);
        body.u32(Math.round(seconds * 25));
        body.u32(Math.round(seconds * 5));
        break;
      case Sensor.RANGE:
        body.name('tof10120');
        body.u8(0x52); // the address its driver claims
        body.u16(4000);
        // A bench reading that sweeps, and negative for "nothing there" on the
        // way back — the two have to be drawn differently and this is the only
        // place a demo can show that.
        {
          const sweep = (seconds * 30) % 200;
          body.i32(sweep < 150 ? Math.round(180 + sweep * 12) : -1);
        }
        body.u32(3);
        body.u32(Math.round(seconds * 50));
        body.u32(Math.round(seconds * 50 * 0.2));
        body.u32(0);
        body.u32(0);
        body.u32(0);
        body.u32(180); // the height it measured while standing
        body.u16(2);
        break;
      case Sensor.BATTERY:
        // The board's 4S pack, sagging very slowly. `volts_cv` and
        // `per_cell_cv` cross the wire in centivolts (`ak_proto.c`,
        // `AK_PROTO_SENSOR_BATTERY`), while thresholds and the ADC pin are in
        // millivolts.
        {
          const pack = this.packReading(seconds);
          body.u8(1); // ready
          body.u8(1); // a reading came back
          body.u8(pack.state);
          body.u8(pack.cells);
          body.u16(pack.voltsCv);
          body.u16(pack.perCellCv);
          body.i16(pack.pinMv);
          body.u16(Math.round(DEMO_BATTERY_RATIO * 1000));
          body.u8(0); // not returning
          body.u16(DEMO_BATTERY_WARN_MV);
          body.u16(DEMO_BATTERY_CRITICAL_MV);
          body.u32(Math.round(seconds * 10));
          body.u32(0);
          body.u32(Math.round(seconds * 10));
        }
        break;
      case Sensor.GPS:
        // **The same position `statusBody` reports**, deliberately: two panels
        // of one app disagreeing about where the aircraft is would be the app
        // contradicting itself, and the Sensors tab is not a second opinion.
        body.u8(1); // have fix
        body.u8(3); // a 3D fix
        body.u8(1); // fix ok
        body.u8(11); // satellites
        body.u8(1); // valid now
        body.i32(Math.round(DEMO_LAT_E7));
        body.i32(Math.round(DEMO_LON_E7));
        body.i32(35_000); // 35 m above the ellipsoid
        body.i32(0); // not moving
        body.i32(0); // course, undefined at rest
        // Home is where it is, because this board has never been anywhere. A
        // distance of 0 is the honest number for an aircraft that has not taken
        // off; inventing a home a hundred metres away would put a marker on a
        // map for a flight that did not happen.
        body.u8(1);
        body.i32(Math.round(DEMO_LAT_E7));
        body.i32(Math.round(DEMO_LON_E7));
        body.i32(0);
        body.i32(0);
        body.u8(0); // not returning
        body.u8(0); // RTH not enabled
        body.u32(Math.round(seconds)); // one fix a second
        body.u32(0);
        body.u32(Math.round(seconds / 5));
        break;
      default:
        // Unreachable: `known` above covers exactly these five.
        return new Uint8Array([SensorStatus.NO_SUCH, topic & 0xff, 0]);
    }

    // **The header goes on here, and only here.** The two refusals above are
    // whole replies of three bytes; this arm is the one that carries a body, and
    // the `present` byte is what tells a client the bytes after it are a reading
    // rather than the next field. Assembling it in the same expression as the
    // body is deliberate: a header written earlier and a body returned later is
    // how one of the two gets forgotten, and forgetting this one produces a
    // reply that reads as a status byte made of the driver name's first letter.
    return concat(new Uint8Array([SensorStatus.OK, topic & 0xff, 1]), body.done());
  }

  /**
   * The board's output descriptors.
   *
   * Four motors then two servos, in the order `main.c`'s `proto_outputs` walks
   * them — motors first, always, because that ordering is what makes an index
   * mean something: a client that showed servos first would name a different
   * pad for every number it sent back.
   *
   * The header carries the split as well as the count, and this body computes
   * the split by *counting the list it is about to write* rather than from the
   * two constants. That is the firmware's own shape (it walks the returned
   * array) and it is the one that cannot go wrong: a demo that reported
   * `4, 2` over a list of five entries would be a contradiction the app has
   * no way to notice.
   *
   * **There is no `NONE` and no `TOO_MANY` here, and that is a fact about this
   * board rather than a gap.** `NONE` is what a board says when it has no
   * outputs or is not ready; this one has six pads and is always ready.
   * `TOO_MANY` needs more than 13 descriptors, which needs a board with more
   * than thirteen pads. The app's parser handles both — `test_proto.c` drives
   * them through the real dispatch and the app's own tests drive them through
   * the parser — but a simulator that manufactured either would be inventing a
   * board shape to exercise a branch, which is the thing this file's header
   * forbids.
   */
  /**
   * One page of the checklist, in the firmware's shape.
   *
   * **The names and their order are `preflight_build`'s**, copied from
   * `firmware/src/core/main.c` so that the tab draws the shape a real board
   * has: twenty-four lines from `console` to `arm`, with `arm` last because it
   * is the one that sums the rest up. The app's tests count on that order, and
   * a demo board that served three invented lines would exercise none of it.
   *
   * **The sentences are this board's readings in the firmware's words.** A
   * sentence here is not a copy of one of `main.c`'s — that would be a second
   * authority on what the firmware says and would drift from it — it is the
   * same *kind* of sentence about the state this simulator is actually in: no
   * receiver, no GPS, a run clock that has been going for a few seconds. What
   * the two share is the format (`<name>: <reading>`), which is what
   * `tools/akproto_firmware_check.py` pins for the real thing.
   *
   * **The rebuild rule is the firmware's, and it is the whole reason this
   * reads `payload[0]` before anything else.** Index zero rebuilds; every other
   * index serves what index zero built. So there is one `built` slot, it is
   * filled on the first request of a walk, and — this is the part worth
   * noticing — a walk that starts at index 3 without ever asking for index 0
   * gets the *previous* walk's checklist rather than a fresh one. That is
   * exactly what a real board does, and modelling it is the only way the app's
   * "the board had 24 lines and now says 12" check can ever fire.
   */
  private preflightBody(payload: Uint8Array): Uint8Array {
    // A short request is refused rather than defaulted, and 0xFF for both
    // fields because neither is known — out of range for both, so a client
    // cannot read "you did not say" as "the board has 255 lines".
    if (payload.length < 3) {
      return new Uint8Array([PreflightStatus.NO_INDEX, 0xff, 0xff]);
    }
    const index = payload[0]!;
    const offset = payload[1]! | (payload[2]! << 8);

    if (index === 0 || this.preflightBuilt === null) {
      this.preflightBuilt = this.buildChecklist();
    }
    const lines = this.preflightBuilt;
    if (lines.length === 0) {
      return new Uint8Array([PreflightStatus.NONE]);
    }
    if (index >= lines.length) {
      return new Uint8Array([PreflightStatus.NO_INDEX, index, lines.length]);
    }

    const line = lines[index]!;
    // The sentence is measured in bytes, not characters, because that is what
    // `total` counts on the board (`strlen`) and what the app asserts a page
    // against. Encoding once and slicing the bytes keeps the two the same
    // number even if a sentence ever carries a multi-byte character.
    const encoder = new TextEncoder();
    const detail = encoder.encode(line.detail);
    const name = encoder.encode(line.name).subarray(0, PREFLIGHT_NAME_MAX);
    // Clamped rather than refused: an offset past the end is a client that has
    // walked too far, and its answer is "there is no more of this sentence".
    const from = Math.min(offset, detail.length);
    const part = detail.subarray(from);

    // Eight bytes of header, then the name, then as much of the sentence as is
    // left. The arithmetic is `ak_proto.c`'s dispatch case: it takes the frame
    // capacity, subtracts the two CRC bytes, and clamps to `5 + 96`; the
    // response builder has already used five. A page that overran would be
    // dropped by `finish_response` on the board and by the app's decoder here,
    // which is a much worse failure than a short page.
    const room = MAX_PAYLOAD - 8 - name.length;
    const page = part.subarray(0, Math.min(part.length, room));

    const body = new Body();
    body.u8(PreflightStatus.OK);
    body.u8(index);
    body.u8(lines.length);
    body.u8(line.verdict);
    body.u8(name.length);
    body.raw(name);
    body.u16(detail.length);
    body.u8(page.length);
    body.raw(page);
    return body.done();
  }

  /**
   * The checklist for the state this board is in right now.
   *
   * Built as one array rather than assembled page by page, because that is what
   * the firmware does and because the count in every page has to be the count
   * of the thing the pages come from.
   *
   * The verdicts are the firmware's three: `FAIL` for something to act on,
   * `PASS` for a check that ran and was happy, `FACT` for a reading that is
   * neither. **This board has no FAIL line, and that is honest rather than
   * tidy** — it is a simulator on a bench with no receiver and no GPS, both of
   * which the firmware reports as readings rather than faults. The FAIL path is
   * driven from the app's own tests and, against a real board, by whatever is
   * actually broken.
   */
  private buildChecklist(): readonly DemoPreflightLine[] {
    if (this.preflightOverride !== null) return this.preflightOverride;
    const since = (Date.now() - this.started) / 1000;
    const seconds = Math.round(since);
    const armed = this.flightState !== 0;
    const fitted = (topic: Sensor) => this.sensors[topic] !== false;
    const airframe = this.airframeIndex();
    const mix = DEMO_AIRFRAME_MIXES[airframe]!;
    const mixFits = mix.motors <= DEMO_OUTPUT_MOTORS && mix.servos <= DEMO_OUTPUT_SERVOS;
    const pack = this.packReading(since);

    // The names, in the firmware's order, with the sentences this board's state
    // gives them. Written as one literal so the order is visible rather than
    // assembled by a loop that could drop a line.
    return [
      { name: 'console', verdict: PreflightVerdict.PASS,
        detail: "console attached to the board's own port" },
      { name: 'clock', verdict: PreflightVerdict.PASS,
        detail: 'clock on the crystal, system 160 MHz, apb1 160 MHz' },
      { name: 'tick', verdict: PreflightVerdict.PASS,
        detail: `tick advanced after ${Math.round(since * 250)} spins` },
      { name: 'outputs', verdict: PreflightVerdict.PASS,
        detail: `dshot 300 kHz, ARR 279, ccr 98/196, ${Math.round(since * 300)} frames sent` },
      { name: 'saved configuration', verdict: PreflightVerdict.PASS,
        detail: this.canSave
          ? 'saved configuration: present and intact'
          : 'saved configuration: none stored' },
      { name: 'fault', verdict: PreflightVerdict.PASS,
        detail: 'no fault recorded since power on' },
      { name: 'airframe', verdict: PreflightVerdict.PASS,
        detail: `airframe ${airframe}: the ${mix.name} mix and a ${mix.fixedWing ? 'fixed wing' : 'quadrotor'} return` },
      { name: 'mix', verdict: mixFits ? PreflightVerdict.PASS : PreflightVerdict.FAIL,
        detail: `outputs: ${DEMO_OUTPUT_MOTORS} motors, ${DEMO_OUTPUT_SERVOS} servos on this board, and the mix needs ${mix.motors} and ${mix.servos}` },
      { name: 'gyro bias', verdict: PreflightVerdict.FACT,
        detail: 'gyro bias: not measured yet - the stored bias stands' },
      { name: 'imu', verdict: PreflightVerdict.FACT,
        detail: fitted(Sensor.IMU) ? 'imu: icm42688p' : 'imu: none fitted - no driver claimed the bus' },
      { name: 'baro', verdict: PreflightVerdict.FACT,
        detail: fitted(Sensor.BARO) ? 'baro: bmp388' : 'baro: none fitted - altitude comes from the gps alone' },
      { name: 'rangefinder', verdict: PreflightVerdict.FACT,
        detail: fitted(Sensor.RANGE)
          ? 'rangefinder: tof10120, nothing in range'
          : 'rangefinder: none fitted - no landing height is measured' },
      { name: 'altitude', verdict: PreflightVerdict.FACT,
        detail: fitted(Sensor.BARO) ? 'altitude: barometer, no gps anchor yet' : 'altitude: none - nothing measures it' },
      { name: 'battery', verdict: PreflightVerdict.FACT,
        detail: fitted(Sensor.BATTERY)
          ? `battery: ${pack.cells}S, ${(pack.voltsCv / 100).toFixed(2)} V, ${(pack.perCellCv / 100).toFixed(2)} V a cell - ${BATTERY_STATES[pack.state] ?? 'ok'}`
          : 'battery: none fitted on this board' },
      { name: 'receiver', verdict: PreflightVerdict.FACT,
        detail: this.receiver === null
          ? 'receiver: this board has no receiver port'
          : `receiver: ${Math.round(since * 26 * 50)} bytes, ${Math.round(since * 50)} frames` },
      { name: 'gps', verdict: PreflightVerdict.FACT,
        detail: fitted(Sensor.GPS) ? `gps: ${Math.round(since * 100)} bytes, 0 nav-pvt, 1 configure attempts` : 'gps: none fitted' },
      { name: 'fix', verdict: PreflightVerdict.FACT,
        detail: 'fix: none yet' },
      { name: 'return', verdict: PreflightVerdict.FACT,
        detail: 'return: off - a lost link stops the aircraft' },
      { name: 'blackbox', verdict: PreflightVerdict.FACT,
        detail: `blackbox: ${Math.round(since * 250)} records` },
      { name: 'long log', verdict: PreflightVerdict.FACT,
        detail: `long log: ${this.logCounts[1] ?? 0} records in retained RAM` },
      { name: 'flash log', verdict: PreflightVerdict.FACT,
        detail: `flash log: ${this.logCounts[2] ?? 0} records` },
      { name: 'link', verdict: PreflightVerdict.FACT,
        detail: armed ? 'link up, armed' : 'link up, disarmed' },
      { name: 'launch', verdict: PreflightVerdict.FACT,
        detail: 'launch: off - no channel' },
      { name: 'arm', verdict: armed ? PreflightVerdict.PASS : PreflightVerdict.FACT,
        detail: armed ? 'arm:       ready' : 'arm:       refused - no receiver has spoken' },
    ];
  }

  private outputInfoBody(): Uint8Array {
    const entries: Uint8Array[] = [];

    for (let i = 0; i < DEMO_OUTPUT_MOTORS; i++) {
      // A motor has no linkage, so the three fields are zeros rather than
      // whatever was in the struct. `proto_outputs` writes them explicitly for
      // this reason: a client reading an uninitialised byte here would draw a
      // reversed motor with a travel it does not have.
      const entry = new Body();
      entry.u8(OutputKind.MOTOR).u8(i).u8(0).i16(0).u16(0);
      entries.push(entry.done());
    }

    for (let i = 0; i < DEMO_OUTPUT_SERVOS; i++) {
      // `ak_servo_trim_defaults`: not reversed, centre at 1500, full stick at
      // half a millisecond either way. Nothing has moved these on this board,
      // and the demo table cannot say otherwise because it has no servo rows.
      const entry = new Body();
      entry.u8(OutputKind.SERVO).u8(i).u8(0).i16(0).u16(DEMO_SERVO_TRAVEL_US);
      entries.push(entry.done());
    }

    const header = new Body();
    header
      .u8(OutputInfoStatus.OK)
      .u8(DEMO_OUTPUT_MOTORS + DEMO_OUTPUT_SERVOS)
      .u8(DEMO_OUTPUT_MOTORS)
      .u8(DEMO_OUTPUT_SERVOS)
      .u8(DEMO_OUTPUT_TEST_MAX_PCT);

    return concat(header.done(), concatAll(entries));
  }

  /**
   * The wire's output test, answering the way `main.c`'s `proto_output_test`
   * answers.
   *
   * The order of the checks is the whole of the behaviour and is copied
   * deliberately, because each one is a sentence a panel shows:
   *
   *  1. **A short frame is refused, not defaulted.** A level that named nothing
   *     must not become a number this simulator chose on a command that spins a
   *     motor. Every field is echoed anyway, `0xFF` where the request did not
   *     carry one, so a client can tell "you did not say" from "I did not do".
   *  2. **A stop is answered before everything.** Not just before the gate —
   *     before the *kind* check and the range check too. It is the one verb
   *     whose job is to be reachable, so it has no state in which it can be
   *     refused.
   *  3. **Op, then the board, then the board's shape, then the gate, then the
   *     clamp.** `op` is the wire's value and is checked here in the dispatch;
   *     `kind` and `index` are facts about the aircraft and are checked against
   *     this board's own shape. Neither is checked twice — a second opinion
   *     about the shape would be a second place for it to be wrong.
   */
  private outputTestBody(args: Uint8Array): Uint8Array {
    if (args.length < 4) {
      // The firmware's own rule for a missing byte: `0xFF` is out of range for
      // both `kind` and `index`, so it cannot be mistaken for a real one.
      return new Uint8Array([
        OutputTestStatus.NO_OP,
        args.length > 0 ? args[0]! : 0xff,
        args.length > 1 ? args[1]! : 0xff,
        args.length > 2 ? args[2]! : 0xff,
        0,
        0,
        0,
      ]);
    }

    const op = args[0]!;
    const kind = args[1]!;
    const index = args[2]!;
    let levelPct = args[3]!;

    let status: OutputTestStatus;
    let remainingMs = 0;

    if (op === OutputTestOp.STOP) {
      this.heldOutput = null;
      levelPct = 0;
      status = OutputTestStatus.STOPPED;
    } else if (op !== OutputTestOp.HOLD) {
      status = OutputTestStatus.NO_OP;
    } else if (kind !== OutputKind.MOTOR && kind !== OutputKind.SERVO) {
      status = OutputTestStatus.NO_OUTPUT;
    } else if (index >= (kind === OutputKind.MOTOR ? DEMO_OUTPUT_MOTORS : DEMO_OUTPUT_SERVOS)) {
      status = OutputTestStatus.NO_OUTPUT;
    } else if (this.has(Feature.GATES_ON_ARMED) && this.isArmed) {
      // The same conditional the write gate uses, and conditional for the same
      // reason: a simulated board asked to model a build without the gate has
      // to model a board that does not close it, or the app's "this firmware
      // does not guard its writes" path has no peer. It stops anything running,
      // because a hold that was legal when it started is not legal if the
      // aircraft armed while it ran.
      this.heldOutput = null;
      this.stats.refused++;
      status = OutputTestStatus.ARMED;
    } else {
      this.applyHold(kind, index, levelPct);
      status = OutputTestStatus.OK;
      remainingMs = DEMO_OUTPUT_TEST_MAX_MS;
    }

    if (status === OutputTestStatus.OK) {
      // Clamped and *reported*, never refused: the client learns the number the
      // board is driving from this byte, which is what lets a button be
      // labelled with what is happening rather than with what was asked for.
      levelPct = Math.min(levelPct, DEMO_OUTPUT_TEST_MAX_PCT);
    } else {
      levelPct = 0;
    }

    return new Uint8Array([
      status,
      op,
      kind,
      index,
      levelPct,
      remainingMs & 0xff,
      (remainingMs >> 8) & 0xff,
    ]);
  }

  /** Records a hold after it has passed every check, clamping the level the way
   *  the firmware does. Split out so the two branches that accept a hold cannot
   *  drift about what accepting means. */
  private applyHold(kind: number, index: number, levelPct: number): void {
    this.heldOutput = {
      kind,
      index,
      levelPct: Math.min(levelPct, DEMO_OUTPUT_TEST_MAX_PCT),
    };
  }

  /**
   * The wire's calibration verb, answering the way `ak_proto.c`'s dispatch and
   * `main.c`'s `proto_calibrate` answer between them.
   *
   * **A session on this board runs on the wall clock, because that is what the
   * firmware's runs on.** `main.c` advances a calibration a sample at a time
   * from the flight loop at the IMU rate, so a gyro calibration of five hundred
   * samples takes half a second of real time and a client watches it by polling
   * `status`. Modelling that with a per-poll counter would be a board that
   * converged in eight requests rather than in time — and the property the
   * wizard exists to show, that the session is still running while the page
   * draws it, would be the one thing the simulator could not produce. Tests
   * drive it with fake timers, exactly as they drive the receiver's counters.
   *
   * **The six faces accumulate and the seventh command is not one.** Each
   * `accel` command samples one face into an accumulator that survives the
   * command, so the whole flow is `status`'s `faces` byte plus the face being
   * sampled — see `AK_PROTO_CALIBRATE_NO_STEP`. Each face's own result is
   * discarded when it is banked, as the firmware's is: three biases and three
   * scales only exist once all six are in.
   *
   * **It never writes a parameter.** The firmware's calibration ends by setting
   * `gyro_bias_roll` and its siblings; this board's table is a subset of the
   * firmware's full table and does not carry them, so a write would be a no-op
   * that silently disagreed with the firmware. The results are reported and
   * stop there, and the panel says so rather than implying the numbers went
   * anywhere.
   */
  private calibrateBody(args: Uint8Array): Uint8Array {
    // The dispatch's argument handling, copied deliberately. A frame that names
    // no complete verb keeps its echo so a client can tell "you did not say"
    // (`0xFF`) from "this build has no such verb"; and VBAT's missing number is
    // answered the same way rather than letting a zero reach a division.
    if (args.length < 1) return this.calibrationReply(CalibrateStatus.NO_VERB, 0xff);

    const verb = args[0]!;
    if (verb > CalibrateVerb.ABORT) return this.calibrationReply(CalibrateStatus.NO_VERB, verb);
    if (verb === CalibrateVerb.VBAT && args.length < 5) {
      return this.calibrationReply(CalibrateStatus.NO_VERB, 0xff);
    }

    // The session is advanced to *now* before anything is decided, so a poll
    // that arrives after the last sample sees a finished session rather than a
    // running one with a stale count.
    this.advanceCalibration();

    if (verb === CalibrateVerb.STATUS) {
      // Ungated on purpose, the firmware's rule: the two verbs that cannot
      // start anything must answer on an armed aircraft too, or a client
      // holding an answer has no way to re-read it.
      return this.calibrationReply(this.calOutcome, this.calVerb);
    }

    if (verb === CalibrateVerb.ABORT) {
      if (!this.calActive) return this.calibrationReply(CalibrateStatus.IDLE, this.calVerb);
      if (this.calVerb === CalibrateVerb.ACCEL) this.calFaces = 0;
      this.endCalibration(CalibrateStatus.OK);
      return this.calibrationReply(CalibrateStatus.OK, this.calVerb);
    }

    // The gate, conditional on the feature bit for the same reason
    // `armedRefusal` is: a board asked to model a build without the gate has to
    // model a board that does not close it.
    if (
      this.has(Feature.GATES_ON_ARMED) &&
      this.isArmed &&
      verb !== CalibrateVerb.STATUS &&
      verb !== CalibrateVerb.ABORT
    ) {
      this.stats.refused++;
      // **The request's verb, not the session's, and this is the one refusal
      // where the two differ.** `ak_proto.c` checks the gate in its own
      // dispatch, *before* the callback runs, so the reply's verb byte is still
      // the one the client sent — the same echo a `NO_VERB` keeps. Every
      // refusal inside the callback (`BUSY`, `NO_FACE`, `IDLE`) is filled from
      // the session instead, because there the reading is owed to a client
      // holding a session it cannot re-read.
      return this.calibrationReply(CalibrateStatus.ARMED, verb);
    }

    if (this.calActive) return this.calibrationReply(CalibrateStatus.BUSY, this.calVerb);

    switch (verb) {
      case CalibrateVerb.GYRO:
      case CalibrateVerb.RC:
        this.beginCalibration(verb, CALIBRATE_NO_STEP);
        break;

      case CalibrateVerb.ACCEL: {
        const face = args.length > 1 ? args[1]! : 0;
        if (face >= DEMO_CAL_FACES) {
          this.stats.refused++;
          return this.calibrationReply(CalibrateStatus.NO_FACE, this.calVerb);
        }
        if ((this.calFaces & (1 << face)) !== 0) {
          // A face already banked is not a face this board can sample again
          // without the accumulator disagreeing with itself. The firmware
          // refuses through `ak_accel_cal_begin`; the answer is the same one.
          this.stats.refused++;
          return this.calibrationReply(CalibrateStatus.NO_FACE, this.calVerb);
        }
        this.beginCalibration(CalibrateVerb.ACCEL, face);
        break;
      }

      case CalibrateVerb.VBAT: {
        // The one verb that finishes inside the request: there is nothing to
        // sample, so the reply is the reading of a session that has already
        // ended and should carry the ratio rather than the state from before.
        //
        // **The status is the one `finishVbat` decided, not a fixed `OK`**, the
        // way `main.c` returns `wire_cal_vbat`'s own answer: a pack outside the
        // bounds is `BAD_VALUE` and a divider with no pack on it is `NOTHING`,
        // and both are answers the panel shows in the board's words. Reporting
        // `OK` over a refusal is how a client ends up drawing a ratio computed
        // from a number the board rejected.
        const vbat = this.finishVbat(args);
        return this.calibrationReply(vbat.status, CalibrateVerb.VBAT, vbat.results);
      }

      default:
        return this.calibrationReply(CalibrateStatus.NO_VERB, verb);
    }

    return this.calibrationReply(CalibrateStatus.OK, verb);
  }

  /** The same thirty-seven bytes whatever the verb, laid out in `ak_proto.c`'s
   *  order so the parser under test has one shape to be wrong about.
   *
   *  `results` defaults to the session's own, and is replaced for `vbat` — the
   *  one verb whose numbers are filled after the measurement rather than left
   *  where a previous session put them. */
  private calibrationReply(
    status: CalibrateStatus,
    verb: number,
    results: readonly number[] | null = null,
  ): Uint8Array {
    const out = new Uint8Array(37);
    const view = new DataView(out.buffer);
    out[0] = status;
    out[1] = verb;
    out[2] = this.calActive ? 1 : 0;
    out[3] = this.calActive ? this.calFace : CALIBRATE_NO_STEP;
    out[4] = this.calFaces;
    view.setUint32(5, this.calSamples(), true);
    view.setUint32(9, 0, true); // rejected — nothing on this board moves
    const values = results ?? this.calResults;
    for (let i = 0; i < CALIBRATE_RESULT; i += 1) {
      view.setInt32(13 + i * 4, values[i] ?? 0, true);
    }
    return out;
  }

  /** Samples the running session has taken, from the wall clock.
   *
   *  A finished session keeps reporting the count it stopped at, which is the
   *  reading that explains the outcome — the same thing `ak_proto.c` does by
   *  leaving `wire_cal.samples` where the session stopped. */
  private calSamples(): number {
    if (!this.calActive) return this.calSamplesAtEnd;
    const elapsed = Date.now() - this.calStartedMs;
    const target = this.calVerb === CalibrateVerb.RC ? DEMO_CAL_RC_FRAMES : DEMO_CAL_SAMPLES;
    const rate = this.calVerb === CalibrateVerb.RC ? DEMO_CAL_RC_HZ : DEMO_CAL_HZ;
    return Math.min(target, Math.floor((elapsed * rate) / 1000));
  }

  private beginCalibration(verb: number, step: number): void {
    this.calVerb = verb;
    this.calActive = true;
    this.calFace = step;
    this.calStartedMs = Date.now();
    this.calSamplesAtEnd = 0;
    this.calOutcome = CalibrateStatus.OK;
    this.calResults = [0, 0, 0, 0, 0, 0];
  }

  private endCalibration(outcome: CalibrateStatus): void {
    this.calSamplesAtEnd = this.calSamples();
    this.calActive = false;
    this.calFace = CALIBRATE_NO_STEP;
    this.calOutcome = outcome;
  }

  /** Move a running session on if its time is up, banking a finished face or
   *  writing the four calibrations' numbers. Called before every decision, so
   *  no verb can answer from a session that has already ended. */
  private advanceCalibration(): void {
    if (!this.calActive) return;
    const target = this.calVerb === CalibrateVerb.RC ? DEMO_CAL_RC_FRAMES : DEMO_CAL_SAMPLES;
    if (this.calSamples() < target) return;

    const verb = this.calVerb;
    // **The face is read before the session is ended, because ending it clears
    // the field.** `endCalibration` puts `calFace` back to
    // `CALIBRATE_NO_STEP`, so banking it afterwards would shift by `0xFF`,
    // which JavaScript reduces modulo 32 to a bit no face owns — every face
    // would come back unbanked and a six-face flow could never complete. The
    // firmware keeps the face in `wire_cal` and reads it before the reset; this
    // is the same ordering, made explicit because here the clearing is one line
    // away from the use.
    const face = this.calFace;
    this.endCalibration(CalibrateStatus.OK);

    if (verb === CalibrateVerb.ACCEL) {
      // Banked, and the face's own numbers are dropped: three biases and three
      // scales only exist once all six are in.
      this.calFaces |= 1 << face;
      this.calResults = [0, 0, 0, 0, 0, 0];
      if ((this.calFaces & CALIBRATE_ALL_FACES) === CALIBRATE_ALL_FACES) {
        this.calResults = [...DEMO_ACCEL_BIAS, ...DEMO_ACCEL_SCALE];
      }
    } else if (verb === CalibrateVerb.GYRO) {
      this.calResults = [...DEMO_GYRO_BIAS, 0, 0, 0];
    } else if (verb === CalibrateVerb.RC) {
      this.calResults = [...DEMO_RC_CENTRE, 0, 0];
    }
  }

  /** `vbat`: the one measurement that finishes inside its request.
   *
   *  The number a person read off a multimeter divided by what the pin behind
   *  the divider actually reads — the board's own arithmetic, not a constant
   *  this file decided. The bounds are `main.c`'s: a pack outside 1–60 V is a
   *  number somebody mistyped, and a pin reading almost nothing is a divider
   *  with no pack on it, which is a different refusal. */
  private finishVbat(args: Uint8Array): { status: CalibrateStatus; results: number[] } {
    const none = [0, 0, 0, 0, 0, 0];
    const view = new DataView(args.buffer, args.byteOffset, args.byteLength);
    const mv = view.getUint32(1, true);
    this.calVerb = CalibrateVerb.VBAT;

    if (mv < 1000 || mv > 60000) {
      this.calOutcome = CalibrateStatus.BAD_VALUE;
      return { status: CalibrateStatus.BAD_VALUE, results: none };
    }

    const pinVolts = DEMO_BATTERY_PIN_MV / 1000;
    // A pin reading almost nothing is a divider with no pack on it, and
    // dividing by it would produce a ratio made of noise. `main.c` refuses with
    // `NOTHING` for the same reason, and it is a different answer from a
    // mistyped voltage: one says "connect the pack", the other "check your
    // meter".
    if (pinVolts < 0.05) {
      this.calOutcome = CalibrateStatus.NOTHING;
      return { status: CalibrateStatus.NOTHING, results: none };
    }

    const ratio = mv / 1000 / pinVolts;
    this.calOutcome = CalibrateStatus.OK;
    this.calSamplesAtEnd = 8;
    return { status: CalibrateStatus.OK, results: [Math.round(ratio * 1e6), 0, 0, 0, 0, 0] };
  }

  /**
   * The wire's mission verb, answering the way `ak_proto.c`'s dispatch and
   * `main.c`'s `proto_mission` answer between them.
   *
   * **This board never claims a mission is running, and that is a property of
   * the simulator rather than a gap.** There is no flight loop in a page: no
   * navigator is sequencing waypoints, so `active` is always false and the state
   * this board is able to produce is exactly "requested but not flying" — which
   * is the two-facts case the whole panel is built around, and the one a
   * simulator that pretended to fly would hide. `index` is `NO_INDEX` for the
   * same reason: there is no waypoint in progress because nothing is progressing
   * through any.
   *
   * **`count` comes out of this board's own table.** `wp_count` is a
   * `main.c` registration and this board's table is a subset that omits it, so
   * the honest answer here is zero — a mission with nothing in it, which is
   * what `START` is then refused for. A test that needs a board with waypoints
   * builds one with `parameters`, and this reads whatever it put there rather
   * than a number this file decided.
   *
   * The order of the checks is the dispatch's, copied deliberately, because each
   * is a sentence the panel shows: a short frame is `NO_VERB` with `0xFF` echoed
   * (the frame did not say), an out-of-range op is `NO_VERB` with the op echoed
   * (this build has no such verb), and no navigator is `NO_NAV` — a different
   * answer from an empty mission, and the whole point of the `navigator` option.
   */
  private missionBody(args: Uint8Array): Uint8Array {
    if (args.length < 1) {
      // The frame did not say which verb. `0xFF` is echoed so a client can tell
      // this from a verb this firmware does not have.
      return this.missionReply(MissionStatus.NO_VERB, 0xff);
    }

    const op = args[0]!;
    if (op > MissionVerb.HOME_CLEAR) {
      return this.missionReply(MissionStatus.NO_VERB, op);
    }

    if (!this.navigator) {
      return this.missionReply(MissionStatus.NO_NAV, op);
    }

    switch (op) {
      case MissionVerb.STATUS:
        break;
      case MissionVerb.START:
        // The console's own order: an empty list is refused before anything is
        // set, so a start with nothing to fly leaves no request behind.
        if (this.wpCount === 0) return this.missionReply(MissionStatus.NO_WAYPOINTS, op);
        this.missionRequested = true;
        this.missionsStarted++;
        break;
      case MissionVerb.STOP:
        // Available whatever the state, and stopping one that is not running is
        // not a no-op: it takes the request back.
        this.missionRequested = false;
        break;
      case MissionVerb.HOME_SET:
        // The demo board reports a 3D fix in `statusBody`, so there is one here;
        // the same fact decides both and the two cannot disagree.
        if (!this.hasFix) return this.missionReply(MissionStatus.NO_FIX, op);
        break;
      case MissionVerb.HOME_CLEAR:
        break;
    }

    return this.missionReply(MissionStatus.OK, op);
  }

  /** The same seventeen bytes whatever the verb, laid out in `ak_proto.c`'s
   *  order so the parser under test has one shape to be wrong about. */
  private missionReply(status: MissionStatus, op: number): Uint8Array {
    const out = new Uint8Array(17);
    const view = new DataView(out.buffer);
    out[0] = status;
    out[1] = op;
    // Never active: there is no navigator flying anything on this board, so the
    // state it can produce is exactly "requested but not flying".
    out[2] = 0;
    out[3] = this.missionRequested ? 1 : 0;
    out[4] = Math.min(this.wpCount, 0xff);
    out[5] = MISSION_NO_INDEX;
    out[6] = Math.min(this.missionChannel, 0xff);
    view.setUint16(7, 0, true); // reached — nothing has been flown
    view.setUint16(9, Math.min(this.missionsStarted, 0xffff), true);
    view.setUint16(11, Math.min(this.missionsCancelled, 0xffff), true);
    view.setInt32(13, 0, true); // hold altitude — nothing is being held
    return out;
  }

  /** This board's `wp_count`, from its own table. Zero when the table has no
   *  such row, which is the truth about a table that does not carry waypoints. */
  private get wpCount(): number {
    return this.numberParam('wp_count');
  }

  private get missionChannel(): number {
    return this.numberParam('mission_channel');
  }

  /** The demo board's 4S bench pack at `seconds` since power-up, shared across
   *  `sensor info` and `preflight` so every tab reports the same pack. */
  private packReading(seconds: number): {
    readonly cells: number;
    readonly cellMv: number;
    readonly packMv: number;
    readonly voltsCv: number;
    readonly perCellCv: number;
    readonly pinMv: number;
    readonly state: number;
  } {
    const cellMv = Math.round(DEMO_BATTERY_CELL_MV - Math.sin(seconds / 60) * 20);
    const packMv = cellMv * DEMO_BATTERY_CELLS;
    const state =
      cellMv > DEMO_BATTERY_WARN_MV ? 1 : cellMv > DEMO_BATTERY_CRITICAL_MV ? 2 : 3;
    return {
      cells: DEMO_BATTERY_CELLS,
      cellMv,
      packMv,
      voltsCv: Math.round(packMv / 10),
      perCellCv: Math.round(cellMv / 10),
      pinMv: Math.round(packMv / DEMO_BATTERY_RATIO),
      state,
    };
  }

  private airframeIndex(): number {
    const raw = this.numberParam('airframe');
    return raw in DEMO_AIRFRAME_MIXES ? raw : 0;
  }

  /** A whole-number row's value, or zero when the row is absent or is not a
   *  number this board can use. Zero is the right default for both rows this
   *  reads: no waypoints and no channel are the states a board without them is
   *  actually in. */
  private numberParam(name: string): number {
    const row = this.parameters.find((p) => p.name === name);
    const value = Number(row?.value ?? '0');
    return Number.isFinite(value) && value > 0 ? Math.trunc(value) : 0;
  }

  /** Whether this board has a usable position fix — the fix type `statusBody`
   *  reports, named so the mission verb and the status panel cannot drift about
   *  whether this aircraft knows where it is. */
  private get hasFix(): boolean {
    return DEMO_FIX_TYPE >= 2;
  }

  private logInfoBody(): Uint8Array {
    const count = this.countFor(this.logSource);
    return new Uint8Array([count & 0xff, (count >> 8) & 0xff]);
  }

  private logGetBody(args: Uint8Array): Uint8Array {
    const index = args.length >= 2 ? args[0]! | (args[1]! << 8) : 0xffff;
    // A refusal is one byte with no body, which is exactly what the firmware
    // sends for an index it cannot give up. A client that treated it as a
    // shorter record would read the next reply's bytes as this one's fields.
    if (this.logRefusals.has(index)) return new Uint8Array([1]);
    if (index >= this.countFor(this.logSource)) return new Uint8Array([1]);
    return concat(new Uint8Array([0]), this.logRecord(index, this.logSource));
  }

  private logSourceBody(args: Uint8Array): Uint8Array {
    const wanted = args.length >= 1 ? args[0]! : 0;
    // A device without a log says it does not have it, and says which source is
    // still selected. Answering "zero records" would be a different statement
    // and a worse one: it reads as an empty log rather than an absent one.
    if (wanted >= this.logCounts.length || this.logCounts[wanted] === null) {
      return new Uint8Array([1, this.logSource, 0, 0]);
    }
    this.logSource = wanted;
    const count = this.countFor(wanted);
    return new Uint8Array([0, wanted, count & 0xff, (count >> 8) & 0xff]);
  }

  /**
   * The request half of the stream: a range and a rate, answered with the range
   * and the rate that will actually be sent.
   *
   * Every number in the reply is a fact about what happens next rather than an
   * echo of what was asked, and the clamping is done here rather than left to
   * the caller — a client that named a range past the end of the ring and got
   * its own numbers back would wait for records that do not exist.
   *
   * `0, source, 0, 0, 0` is "nothing will be sent", and it is the same answer
   * whether the range named no records or the rate was zero. That is the
   * firmware's choice and it is copied rather than improved: the client's job
   * is to notice no stream is coming, not to be told which of two sentences to
   * print. A *missing* log is the different answer, `1`, because "there is no
   * such ring here" is a fact about the board.
   *
   * `this.logSource` is not moved. It selects what `log get` reads, and a
   * person reading one record at a time should not have their selection moved
   * by a stream they started and stopped.
   */
  private logStreamBody(args: Uint8Array): Uint8Array {
    // A short frame is refused rather than defaulted: the defaults here would
    // all be harmful, and a request that named no range would become "the whole
    // log".
    if (args.length < 6) return new Uint8Array([1, 0, 0, 0, 0, 0, 0]);
    const wanted = args[0]!;
    const first = args[1]! | (args[2]! << 8);
    let count = args[3]! | (args[4]! << 8);
    let rate = args[5]!;

    if (wanted >= this.logCounts.length || this.logCounts[wanted] === null) {
      return new Uint8Array([1, wanted, 0, 0, 0, 0, 0]);
    }
    const total = this.countFor(wanted);
    const start = Math.min(first, total);
    count = Math.min(count, total - start);
    // The same three-way "nothing will be sent" the firmware collapses into one
    // answer: an empty range, a zero rate, or a link that cannot push. Kept as
    // one branch because it *is* one answer on the wire — a client that had to
    // tell them apart would be reading a distinction the protocol does not make.
    if (!this.canStream || count === 0 || rate === 0) {
      this.logStreamHz = 0;
      return new Uint8Array([0, wanted, 0, 0, 0, 0, 0]);
    }
    rate = Math.min(rate, LOG_STREAM_MAX_HZ);

    this.logStreamSource = wanted;
    this.logStreamIndex = start;
    this.logStreamEnd = start + count;
    this.logStreamHz = rate;
    // The clock is not restarted here. `poll` notices the rate changed and does
    // it then, because this board has no clock of its own to read — the only
    // time it knows is the one it is polled with.
    return new Uint8Array([
      0,
      wanted,
      start & 0xff,
      (start >> 8) & 0xff,
      count & 0xff,
      (count >> 8) & 0xff,
      rate,
    ]);
  }

  private telemetryBody(args: Uint8Array): Uint8Array {
    const wanted = Math.min(args.length >= 1 ? args[0]! : 0, TELEMETRY_MAX_HZ);
    this.telemetryHz = wanted;
    this.nextTelemetryAt = 0;
    return new Uint8Array([wanted]);
  }

  private countFor(source: number): number {
    const count = this.logCounts[source];
    return typeof count === 'number' ? count : 0;
  }

  /**
   * One record, in the shape of the ring it is being read out of.
   *
   * `source` is only used for its rate: the three rings are sampled at 250 Hz,
   * 25 Hz and 5 Hz, so the same index is a different instant in each. The
   * waveform itself stays synthetic and regular whatever the ring, on purpose —
   * a record that looked like a real flight would be a record someone could
   * mistake for one.
   *
   * One thing does move on its own: the notch centre, which steps in when this
   * board's motor column does (index 40, where the synthetic arming point is)
   * and creeps up from there. A column that never moves is a column nobody can
   * tell from a stuck one, and the panel this feeds exists to show a centre
   * tracking a fundamental.
   */
  private logRecord(index: number, source: number): Uint8Array {
    const body = new Uint8Array(this.logRecordBytes);
    const view = new DataView(body.buffer);
    const phase = index / 24;
    const step = LOG_RECORD_STEP_MS[source] ?? LOG_RECORD_STEP_MS[0]!;
    // The motors are turning from index 40 on, which is where this board's
    // motor column goes non-zero: before that there is nothing to notch out.
    const turning = index >= 40;
    const ripple = turning ? Math.round(Math.sin(index * 2.4) * DEMO_RIPPLE) : 0;
    view.setUint32(0, index * step, true);
    view.setInt16(4, Math.round(Math.sin(phase) * 120) + ripple, true);
    view.setInt16(6, Math.round(Math.cos(phase) * 90) + ripple, true);
    view.setInt16(8, Math.round(Math.sin(phase / 3) * 40), true);
    view.setInt16(10, Math.round(Math.sin(phase / 2) * 30), true);
    view.setInt16(12, Math.round(Math.cos(phase / 2) * 20), true);
    view.setInt16(14, 1000, true);
    view.setInt16(16, Math.round(Math.sin(phase) * 150), true);
    view.setInt16(18, Math.round(Math.cos(phase) * 110), true);
    view.setInt16(20, 0, true);
    view.setInt32(22, Math.round(Math.sin(phase / 8) * 12000), true);
    view.setInt16(26, 1500, true);
    view.setInt16(28, 1500, true);
    view.setInt16(30, 1500, true);
    view.setInt16(32, index < 40 ? 1000 : 1600, true);
    body[34] = Math.round(Math.sin(phase) * 100) & 0xff;
    body[35] = Math.round(Math.cos(phase) * 100) & 0xff;
    body[36] = 0;
    for (let motor = 0; motor < 4; motor++) {
      body[37 + motor] = index < 40 ? 0 : 120 + motor * 4;
    }
    body[41] = index < 40 ? 0 : 1;
    body[42] = 0;
    view.setInt32(43, Math.round(51.5e7), true);
    view.setInt32(47, Math.round(-0.12e7), true);
    if (this.logRecordBytes > LOG_RECORD_V2_BYTES) {
      // Version 3's tail, at the wire offsets the contract publishes (51, 57,
      // 63) — which are four bytes past the struct's `lon_e7`, not the struct's
      // own offsets: the encoder drops the padding the struct carries.
      // The filtered column is the smooth waveform with the ripple taken out,
      // which is what a low-pass does to it, so the two columns differ by
      // exactly the thing the field is for.
      view.setInt16(51, Math.round(Math.sin(phase) * 120), true);
      view.setInt16(53, Math.round(Math.cos(phase) * 90), true);
      view.setInt16(55, Math.round(Math.sin(phase / 3) * 40), true);
      // x and y carry the ripple, so x and y are the axes with a notch engaged;
      // z is quiet and says so with a zero centre, which is the other reading.
      const centre = turning ? DEMO_NOTCH_START_HZ + Math.floor(index / 8) : 0;
      view.setUint16(57, centre, true);
      view.setUint16(59, centre, true);
      view.setUint16(61, 0, true);
      body[63] = turning ? 1 : 0;
      body[64] = turning ? 1 : 0;
      body[65] = 0;
    }
    if (this.logRecordBytes > LOG_RECORD_V3_BYTES) {
      // Version 4's tail (roadmap 4.1), at the wire offsets: the clock at 66,
      // the setpoints at 70, P/I/D at 76/79/82, the pack at 85. The setpoint
      // is what the rolled attitude above would ask for, the P term follows
      // the error between it and the gyro, I creeps, and D carries the
      // ripple - the term a notch exists to keep quiet.
      view.setUint32(66, (index * step * 1000 + 123) >>> 0, true);
      const setpoint = [
        Math.round(Math.cos(phase) * 150),
        Math.round(-Math.sin(phase) * 110),
        0,
      ];
      const gyro = [view.getInt16(4, true), view.getInt16(6, true), view.getInt16(8, true)];
      for (let axis = 0; axis < 3; axis++) {
        const clamp = (v: number) => Math.max(-127, Math.min(127, Math.round(v)));
        view.setInt16(70 + axis * 2, setpoint[axis]!, true);
        body[76 + axis] = clamp((setpoint[axis]! - gyro[axis]!) / 8) & 0xff;
        body[79 + axis] = turning ? clamp(Math.floor((index - 40) / 16) - axis) & 0xff : 0;
        body[82 + axis] = clamp(ripple / 4) & 0xff;
      }
      // The same 4S 16.4 V pack at rest, sagging under the motors once they
      // turn, with the flag that says the number is a reading.
      const idlePackMv = DEMO_BATTERY_CELLS * DEMO_BATTERY_CELL_MV;
      view.setUint16(
        85,
        turning ? idlePackMv - 200 - Math.floor((index - 40) / 4) : idlePackMv,
        true,
      );
      body[42] = body[42]! | 0x10;
    }
    if (this.logRecordBytes > LOG_RECORD_V4_BYTES) {
      // Version 5's (roadmap 6.3), at 87 and 88: the supervisor supervising
      // (state 1, no trip) once the motors turn, idle before, and a shadow
      // that is the active roll and pitch torque scaled by three quarters -
      // a candidate that agrees in sign and is softer, so the Blackbox tab's
      // comparison has two traces that differ and can be told apart. The
      // flags say a shadow is configured and its output was usable.
      body[87] = turning ? 0x01 : 0x00;
      body[88] = Math.round(view.getInt8(34) * 0.75) & 0xff;
      body[89] = Math.round(view.getInt8(35) * 0.75) & 0xff;
      body[90] = 0;
      body[42] = body[42]! | 0x40 | 0x80;
    }
    return body;
  }

  private statusBody(uptimeMs: number): Uint8Array {
    // The arming tail is written iff the board claims `ARM_FLAGS`, because the
    // firmware's rule is that the bit and the bytes are written together. With
    // the word absent (`features: null`) this stays 22 bytes and the app's
    // "this firmware predates the field" path is exercised against a peer.
    const tail = this.has(Feature.ARM_FLAGS) ? 8 : 0;
    const out = new Uint8Array(22 + tail);
    const view = new DataView(out.buffer);
    const seconds = uptimeMs / 1000;
    out[0] = this.flightState;
    out[1] = 1; // the link this frame arrived on is by definition live
    out[2] = DEMO_FIX_TYPE; // a 3D fix
    out[3] = 11;
    view.setInt16(4, Math.round(Math.sin(seconds / 3) * 80), true);
    view.setInt16(6, Math.round(Math.cos(seconds / 4) * 50), true);
    view.setInt16(8, Math.round(((seconds * 12) % 360) * 10), true);
    view.setInt32(10, Math.round(DEMO_LAT_E7), true);
    view.setInt32(14, Math.round(DEMO_LON_E7), true);
    const activeMotors = DEMO_AIRFRAME_MIXES[this.airframeIndex()]!.motors;
    for (let motor = 0; motor < 4; motor++) {
      out[18 + motor] = this.isArmed && motor < activeMotors ? 128 + motor * 6 : 0;
    }
    if (tail !== 0) {
      // This board's aircraft has nothing in the way: its receiver speaks, its
      // IMU is present and level and it is not in failsafe. So the word is
      // zero, and `requested` says whether that is an answer or merely the
      // switch being off. The details are zero because their bits are clear —
      // the firmware zeroes them too, and a panel must never read them without
      // their bit.
      view.setUint32(22, 0, true);
      out[26] = this.isArmed ? 1 : 0;
      out[27] = 0;
      view.setInt16(28, 0, true);
    }
    return out;
  }
}

/**
 * Whether the table would take this text, and if not, why — in the table's own
 * voice. The firmware's message is `out of range 0.000..2.000`, and this keeps
 * that shape so a person sees the same sentence from the demo, the simulator
 * and a board.
 */
function check(item: DemoParameter, text: string): string | null {
  const type = item.type ?? 'float';
  if (type === 'u32') {
    if (!/^\d+$/.test(text.trim())) return `"${text}" is not a whole number`;
  } else if (!Number.isFinite(Number(text))) {
    return `"${text}" is not a number`;
  }

  const value = Number(text);
  const { min, max } = item;
  if (typeof min === 'number' && value < min) return outOfRange(item);
  if (typeof max === 'number' && value > max) return outOfRange(item);
  return null;
}

function outOfRange(item: DemoParameter): string {
  const decimals = item.decimals ?? 3;
  const min = (item.min ?? 0).toFixed(decimals);
  const max = (item.max ?? 0).toFixed(decimals);
  // The firmware writes `0.000..2.000` with no spaces; matched exactly so the
  // app's tests can compare a demo refusal against a captured one.
  return `out of range ${min}..${max}`;
}

function format(item: DemoParameter, text: string): string {
  const decimals = item.decimals ?? 3;
  if ((item.type ?? 'float') === 'u32') return String(Math.trunc(Number(text)));
  return Number(text).toFixed(decimals);
}

/**
 * One `param info` entry, in the byte order `ak_proto.c` writes it.
 *
 * `type` comes first and the shape of the bounds follows from it, which is why
 * a text parameter and a numeric one can share an entry layout at all: the
 * reader knows which of the two it is holding before it has to know how long the
 * next field is.
 */
function infoEntry(item: DemoParameter): Uint8Array {
  const type = (item.type ?? 'float') === 'u32' ? ParamType.U32 : ParamType.FLOAT;
  const decimals = type === ParamType.U32 ? 0 : (item.decimals ?? 3);
  const parts: Uint8Array[] = [
    cstring(item.name),
    // type, group, decimals, flags. The demo board has no secret parameters and
    // no `AK_PARAM_SEEN` — those are statements a running firmware makes about
    // its own storage, and this board has none.
    new Uint8Array([type, item.group ?? 0, decimals, 0]),
  ];
  // A text parameter would put its `max_len` in the byte a numeric one begins
  // its minimum in; `DemoParameter.type` is only ever `float` or `u32`, so this
  // board never writes that shape. It is named here rather than silently
  // omitted because the layout is the protocol's and a reader comparing this
  // function against `case AK_PROTO_CMD_PARAM_INFO` in `ak_proto.c` should find
  // the difference stated rather than have to work it out.
  parts.push(cstring(boundText(item.min, decimals)));
  parts.push(cstring(boundText(item.max, decimals)));
  parts.push(cstring(item.default ?? item.value));
  return concatAll(parts);
}

/**
 * A bound as the firmware would print it, or the empty string.
 *
 * Empty is the honest answer for a parameter with no bound this file can state:
 * `boundFromText` reads it as `null` and the panel then shows no range, which is
 * a different thing from a range of zero.
 */
function boundText(value: number | null | undefined, decimals: number): string {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '';
  return value.toFixed(decimals);
}

/**
 * A centre-out stick reading, arithmetically identical to the firmware's
 * `centred()` in `ak_rc.c`.
 *
 * **This is the demo board being the firmware, and it is written out here so
 * that no part of the app can be tempted to do it.** The firmware owns the
 * decode because `rc_min`, `rc_mid`, `rc_max` and `rc_deadband` are
 * *parameters*: a board that has been through `calibrate rc` holds different
 * numbers from these, and a client recomputing the sticks from a calibration it
 * read once — or from its own idea of the defaults — would show a person sticks
 * the aircraft is not flying. The reply carries the decode for exactly that
 * reason, and `src/session/aerialkit.ts` only ever renders it.
 *
 * The deadband is the part that bites: the firmware compares the *scaled* value
 * against it and snaps to zero rather than scaling the deadband into counts, so
 * a near-centre count reads as exactly zero here and not as a small number that
 * happens to look like noise.
 */
function mirrorCentred(raw: number, deadband: number): number {
  let value: number;
  if (raw >= DEMO_RC_MID) {
    const span = DEMO_RC_MAX - DEMO_RC_MID;
    value = span > 0 ? (raw - DEMO_RC_MID) / span : 0;
  } else {
    const span = DEMO_RC_MID - DEMO_RC_MIN;
    value = span > 0 ? -((DEMO_RC_MID - raw) / span) : 0;
  }
  value = Math.max(-1, Math.min(1, value));
  return Math.abs(value) < deadband ? 0 : value;
}

function clamp01(value: number): number {
  return Math.max(0, Math.min(1, value));
}

function refusal(status: SetStatus, message: string): Uint8Array {
  return concat(new Uint8Array([status]), cstring(message));
}

function concatAll(parts: readonly Uint8Array[]): Uint8Array {
  const out = new Uint8Array(parts.reduce((n, part) => n + part.length, 0));
  let at = 0;
  for (const part of parts) {
    out.set(part, at);
    at += part.length;
  }
  return out;
}

function cstring(text: string): Uint8Array {
  const body = new TextEncoder().encode(text);
  const out = new Uint8Array(body.length + 1);
  out.set(body, 0);
  return out;
}

/** Little-endian u32 at a known offset. The firmware appends these with
 *  `append_u32le` (`ak_proto.c`); the byte order is a property of the protocol,
 *  not of the host, so it is written out rather than taken from a `DataView`
 *  whose default is big-endian. */
function writeU32le(out: Uint8Array, at: number, value: number): void {
  out[at] = value & 0xff;
  out[at + 1] = (value >>> 8) & 0xff;
  out[at + 2] = (value >>> 16) & 0xff;
  out[at + 3] = (value >>> 24) & 0xff;
}

/**
 * A sensor body under construction.
 *
 * A builder rather than an array and a running offset, because the two mistakes
 * this file can make are both invisible under the offset style: writing a field
 * at the wrong offset overwrites the field before it, and a `Uint8Array` write
 * past the end is *silently dropped* rather than thrown. Under a builder a
 * missing field shortens the body, which the client refuses by length, and
 * there is no place to get an offset wrong.
 *
 * The wording of each method matches the `append_*` function in `ak_proto.c`
 * that produces the same bytes, so a body here can be read against the firmware
 * line by line.
 */
class Body {
  private readonly parts: Uint8Array[] = [];

  private le(bytes: number, value: number, signed: boolean): this {
    const out = new Uint8Array(bytes);
    const view = new DataView(out.buffer);
    const at = 0;
    if (bytes === 2) {
      if (signed) view.setInt16(at, value, true);
      else view.setUint16(at, value & 0xffff, true);
    } else if (signed) {
      view.setInt32(at, value | 0, true);
    } else {
      view.setUint32(at, value >>> 0, true);
    }
    this.parts.push(out);
    return this;
  }

  u8(value: number): this {
    this.parts.push(new Uint8Array([value & 0xff]));
    return this;
  }

  /** Bytes already in the wire's shape — a length-prefixed name, a slice of a
   *  sentence. Copied rather than retained, so a caller that reuses its buffer
   *  cannot rewrite a body that has already been built. */
  raw(bytes: Uint8Array): this {
    this.parts.push(bytes.slice());
    return this;
  }

  u16(value: number): this {
    return this.le(2, value, false);
  }

  i16(value: number): this {
    return this.le(2, value, true);
  }

  u32(value: number): this {
    return this.le(4, value, false);
  }

  i32(value: number): this {
    return this.le(4, value, true);
  }

  /** `append_name`: exactly `SENSOR_NAME_LENGTH` bytes, NUL-padded, and **cut
   *  rather than refused** if the name is too long — the field has no room to
   *  say "too long" in, which is why the firmware's own `append_name` does the
   *  same. A name that exactly fills the field carries no terminator, which is
   *  a legal name and is why the client reads it fixed-width. */
  name(text: string): this {
    const bytes = new TextEncoder().encode(text).subarray(0, SENSOR_NAME_LENGTH);
    const out = new Uint8Array(SENSOR_NAME_LENGTH);
    out.set(bytes, 0);
    this.parts.push(out);
    return this;
  }

  done(): Uint8Array {
    let total = 0;
    for (const part of this.parts) total += part.length;
    const out = new Uint8Array(total);
    let at = 0;
    for (const part of this.parts) {
      out.set(part, at);
      at += part.length;
    }
    return out;
  }
}

function concat(a: Uint8Array, b: Uint8Array): Uint8Array {
  const out = new Uint8Array(a.length + b.length);
  out.set(a, 0);
  out.set(b, a.length);
  return out;
}
