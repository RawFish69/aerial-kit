import { readFileSync } from 'node:fs';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import {
  CALIBRATE_FACES,
  CALIBRATE_NO_SESSION,
  CALIBRATE_NO_STEP,
  CALIBRATE_STATUS_TEXT,
  CalibrateStatus,
  CalibrateVerb,
  Command,
  UNKNOWN_COMMAND,
} from '../src/protocol/constants';
import { buildFrame } from '../src/protocol/frame';
import { AerialKitClient } from '../src/protocol/client';
import { parseCalibration, ProtocolError } from '../src/protocol/messages';
import { AerialKitSession, DEFAULT_CALIBRATION_POLL_MS } from '../src/session/aerialkit';
import { BoardLink, FakeClock, LinkTransport, makeBoard, settle } from './helpers';
import { DemoBoard } from '../src/transport/demo-board';

/**
 * The calibration wizard, from the wire up.
 *
 * **This opcode's reply is a reading rather than an acknowledgement**, and every
 * test here is a consequence of that. The three kinds of thing worth checking
 * are different kinds:
 *
 *  - **Offsets, at the parser.** A 37-byte reply with two `u32` counts and six
 *    **signed** results. `gyro_bias_dps` for a level aircraft is a few hundred
 *    mdps on one axis and a few hundred the *other* way on another, so a reader
 *    that took the results as unsigned would report a bias of four billion. The
 *    hand-built payloads below are the point: a payload built by the same code
 *    under test would agree with it about a wrong offset.
 *  - **Which byte the verb is.** It is the *session's* verb, not an echo of the
 *    request — a `status` poll during a gyro calibration says `gyro`. The one
 *    exception is the armed refusal, and it is checked against the demo board
 *    because it is the one place the two differ.
 *  - **The session over time, at the session.** A gyro calibration is 500
 *    samples at 1 kHz; the demo board runs it against the wall clock so the
 *    session is *still running while a page draws it*, and `vi.useFakeTimers()`
 *    is how a test moves that clock. A session that finished inside the request
 *    would make the whole wizard's progress bar untestable and, worse, would be
 *    a simulator that could not produce the thing the wizard exists to show.
 *
 * **The demo board never writes a parameter when a calibration finishes**, and
 * one test pins that: its table is a 33-row subset of `ak_flight.c`'s ninety-two
 * and may not carry `gyro_bias_dps`, so a write would be a silent disagreement
 * with the firmware rather than a demonstration of it. The panel is what says
 * the numbers went nowhere; this file is what keeps the board from pretending
 * otherwise.
 */

const STALE_AFTER = 2000;
const CAL_POLL_MS = 250;

interface Built {
  session: AerialKitSession;
  board: DemoBoard;
  link: BoardLink;
  clock: FakeClock;
}

async function connect(options: { features?: number | null; armed?: boolean } = {}): Promise<Built> {
  const clock = new FakeClock();
  const board = makeBoard({
    ...(options.features === undefined ? {} : { features: options.features }),
    ...(options.armed === undefined ? {} : { armed: options.armed }),
  });
  const link = new BoardLink(board);
  const session = new AerialKitSession(new LinkTransport(link), {
    now: clock.now,
    staleAfterMs: STALE_AFTER,
    pollMs: 1_000_000,
    calibrationPollMs: CAL_POLL_MS,
  });
  await session.open();
  await session.refresh();
  return { session, board, link, clock };
}

/** Move time on. One call, because under `vi.useFakeTimers()` the mocked
 *  `Date.now()` and the mocked timer queue are the same clock: advancing the
 *  timers moves the wall clock the demo board samples against *and* fires the
 *  page's own calibration poll. Calling `setSystemTime` first would move it
 *  twice, which reads as a session that finished in half the time it should. */
async function runBoardFor(ms: number): Promise<void> {
  await vi.advanceTimersByTimeAsync(ms);
  await settle();
}

/** Read a file out of the `aerialkit` tree, by path relative to its root.
 *
 *  Read by path rather than by `URL`, for two reasons that are both about this
 *  suite rather than about the file. It runs in the jsdom environment, whose
 *  `URL` is jsdom's own class rather than Node's, and `readFileSync` checks
 *  `instanceof URL` against the native one — so a URL object from here is
 *  rejected as "not a path". And Vite hands a module its URL with a `/@fs`
 *  prefix, which is a dev-server convention rather than a filesystem path.
 *  Stripping it keeps this relative to the *test file* rather than to whatever
 *  directory the runner happened to start in. */
function aerialkitFile(relative: string): string {
  const path = new URL(`../../../firmware/${relative}`, import.meta.url).pathname.replace(
    /^\/@fs/,
    '',
  );
  return readFileSync(path, 'utf8');
}

/** The Python names its statuses by constant; `CalibrateStatus` names the same
 *  ones by member. This is the mapping between the two spellings, written out
 *  so a status added on one side shows up as a mismatch rather than being
 *  silently skipped by a lookup that found nothing. */
const CALIBRATE_STATUS_BY_PYTHON_NAME: Readonly<Record<string, CalibrateStatus>> = {
  OK: CalibrateStatus.OK,
  NO_VERB: CalibrateStatus.NO_VERB,
  ARMED: CalibrateStatus.ARMED,
  BUSY: CalibrateStatus.BUSY,
  NOTHING: CalibrateStatus.NOTHING,
  NO_SAMPLES: CalibrateStatus.NO_SAMPLES,
  IMPLAUSIBLE: CalibrateStatus.IMPLAUSIBLE,
  IDLE: CalibrateStatus.IDLE,
  NO_FACE: CalibrateStatus.NO_FACE,
  BAD_VALUE: CalibrateStatus.BAD_VALUE,
};

function byStatusName(name: string): CalibrateStatus | undefined {
  return CALIBRATE_STATUS_BY_PYTHON_NAME[name];
}

let clients: AerialKitClient[] = [];

function clientOn(board: DemoBoard): AerialKitClient {
  const client = new AerialKitClient(new BoardLink(board));
  clients.push(client);
  return client;
}

beforeEach(() => {
  vi.useFakeTimers();
});

afterEach(() => {
  for (const client of clients) client.close();
  clients = [];
  vi.useRealTimers();
});

// ---- hand-built payloads --------------------------------------------------

class Wire {
  private readonly bytes: number[] = [];
  u8(value: number): this {
    this.bytes.push(value & 0xff);
    return this;
  }
  u32(value: number): this {
    for (let shift = 0; shift < 32; shift += 8) this.bytes.push((value >>> shift) & 0xff);
    return this;
  }
  i32(value: number): this {
    // `>>>` on a negative would sign-extend the top byte and produce a number
    // the firmware never writes, so the two's-complement form is built by hand.
    return this.u32(value < 0 ? value + 0x1_0000_0000 : value);
  }
  done(): Uint8Array {
    return Uint8Array.from(this.bytes);
  }
}

/** One calibrate reply, in `ak_proto.c`'s order. */
function calibrationReply(fields: {
  status: number;
  verb: number;
  active?: boolean;
  step?: number;
  faces?: number;
  samples?: number;
  rejected?: number;
  results?: readonly number[];
}): Uint8Array {
  const wire = new Wire()
    .u8(fields.status)
    .u8(fields.verb)
    .u8(fields.active === true ? 1 : 0)
    .u8(fields.step ?? CALIBRATE_NO_STEP)
    .u8(fields.faces ?? 0)
    .u32(fields.samples ?? 0)
    .u32(fields.rejected ?? 0);
  const results = fields.results ?? [0, 0, 0, 0, 0, 0];
  for (let i = 0; i < 6; i += 1) wire.i32(results[i] ?? 0);
  return wire.done();
}

describe('the calibrate reply, at the parser', () => {
  it('reads a running gyro session field by field', () => {
    const state = parseCalibration(
      calibrationReply({
        status: CalibrateStatus.OK,
        verb: CalibrateVerb.GYRO,
        active: true,
        samples: 137,
        rejected: 2,
      }),
    );

    expect(state.status).toBe(CalibrateStatus.OK);
    expect(state.verb).toBe(CalibrateVerb.GYRO);
    expect(state.verbRaw).toBe(CalibrateVerb.GYRO);
    expect(state.active).toBe(true);
    expect(state.samples).toBe(137);
    expect(state.rejected).toBe(2);
    // A gyro calibration has no faces, so `step` is the wire's `NO_STEP` and
    // must read as null rather than as face zero — which is a real face.
    expect(state.step).toBeNull();
    expect(state.faces).toBe(0);
    expect(state.facesDone).toBe(0);
  });

  it('reads the six results as signed', () => {
    // The shape a level aircraft produces: three axes, two of them negative.
    const state = parseCalibration(
      calibrationReply({
        status: CalibrateStatus.OK,
        verb: CalibrateVerb.GYRO,
        results: [1180, -760, 430, 0, 0, 0],
      }),
    );

    expect(state.results).toEqual([1180, -760, 430, 0, 0, 0]);
    expect(state.resultNames).toEqual([
      'bias roll (mdps)',
      'bias pitch (mdps)',
      'bias yaw (mdps)',
    ]);
  });

  it('reads the accel flow the same bytes, named differently', () => {
    const state = parseCalibration(
      calibrationReply({
        status: CalibrateStatus.OK,
        verb: CalibrateVerb.ACCEL,
        faces: 0b001011,
        active: true,
        step: 3,
        results: [0, 0, 0, 0, 0, 0],
      }),
    );

    expect(state.active).toBe(true);
    expect(state.step).toBe(3);
    expect(state.faces).toBe(0b001011);
    expect(state.facesDone).toBe(3);
    expect(state.resultNames).toEqual([
      'bias x (ug)',
      'bias y (ug)',
      'bias z (ug)',
      'scale x (x1e6)',
      'scale y (x1e6)',
      'scale z (x1e6)',
    ]);
  });

  it('resolves a status verb as a session, and NO_SESSION as no session', () => {
    // The distinction this parser exists for. `STATUS` names a session that
    // exists and is idle; `NO_SESSION` names a board that has never had one.
    // Both come with six zero results.
    const idle = parseCalibration(
      calibrationReply({ status: CalibrateStatus.OK, verb: CalibrateVerb.STATUS }),
    );
    expect(idle.verb).toBe(CalibrateVerb.STATUS);
    expect(idle.resultNames).toEqual([]);

    const never = parseCalibration(
      calibrationReply({ status: CalibrateStatus.OK, verb: CALIBRATE_NO_SESSION }),
    );
    expect(never.verb).toBeNull();
    expect(never.verbRaw).toBe(CALIBRATE_NO_SESSION);
    expect(never.resultNames).toEqual([]);
  });

  it('refuses 0x7F as a build that predates the opcode, not as a status', () => {
    expect(() => parseCalibration(calibrationReply({ status: UNKNOWN_COMMAND, verb: 0xff }))).toThrow(
      ProtocolError,
    );
  });

  it('refuses a status it does not define', () => {
    expect(() => parseCalibration(calibrationReply({ status: 200, verb: 0xff }))).toThrow(
      /is not one this protocol defines/,
    );
  });

  it('refuses a reply that is not 37 bytes', () => {
    expect(() => parseCalibration(new Uint8Array(20))).toThrow(ProtocolError);
    const long = new Uint8Array(38);
    long[0] = CalibrateStatus.OK;
    expect(() => parseCalibration(long)).toThrow(/every calibrate reply is 37 bytes/);
  });
});

// ---- the session, over time -----------------------------------------------

describe('the calibration session', () => {
  it('never queues a second ask behind a slow board', async () => {
    const { session, link } = await connect();
    // The demo board samples against `Date.now`. Held still, the session stays
    // active and the follow timer keeps running.
    const frozen = vi.spyOn(Date, 'now').mockReturnValue(Date.now());
    session.watchCalibration(true);
    await settle();
    await session.calibrate(CalibrateVerb.GYRO);
    await settle();
    expect(session.snapshot.calibration.watching).toBe(true);

    const write = link.write.bind(link);
    let asked = 0;
    link.write = (bytes) => {
      if (bytes[3] === Command.CALIBRATE) asked += 1;
      setTimeout(() => write(bytes), DEFAULT_CALIBRATION_POLL_MS * 2.5);
    };

    await vi.advanceTimersByTimeAsync(DEFAULT_CALIBRATION_POLL_MS * 40);
    expect(asked).toBeGreaterThan(5);

    session.watchCalibration(false);
    const before = asked;
    await vi.advanceTimersByTimeAsync(DEFAULT_CALIBRATION_POLL_MS * 100);
    expect(asked - before).toBeLessThanOrEqual(0);
    frozen.mockRestore();
  });

  it('reports no session on a board that has never calibrated', async () => {
    const { session } = await connect();
    await session.calibrate(CalibrateVerb.STATUS);
    await settle();

    const reading = session.snapshot.calibration;
    expect(reading.state?.status).toBe(CalibrateStatus.OK);
    expect(reading.state?.verbRaw).toBe(CALIBRATE_NO_SESSION);
    expect(reading.state?.verb).toBeNull();
    expect(reading.state?.active).toBe(false);
    expect(reading.watching).toBe(false);
  });

  it('runs a gyro calibration across several polls and keeps the numbers', async () => {
    const { session } = await connect();
    session.watchCalibration(true);
    await settle();

    await session.calibrate(CalibrateVerb.GYRO);
    await settle();

    // Still sampling: 500 samples at 1 kHz is half a second, and nothing has
    // moved the clock yet.
    expect(session.snapshot.calibration.state?.active).toBe(true);
    expect(session.snapshot.calibration.state?.verb).toBe(CalibrateVerb.GYRO);
    expect(session.snapshot.calibration.watching).toBe(true);

    await runBoardFor(250);
    const midway = session.snapshot.calibration.state;
    expect(midway?.active).toBe(true);
    const partway = midway?.samples ?? 0;
    expect(partway).toBeGreaterThan(0);
    expect(partway).toBeLessThan(500);

    await runBoardFor(400);
    const done = session.snapshot.calibration.state;
    expect(done?.active).toBe(false);
    expect(done?.samples).toBe(500);
    expect(done?.results.slice(0, 3)).toEqual([1180, -760, 430]);
    // The follow stops on its own when the board says the session ended.
    expect(session.snapshot.calibration.watching).toBe(false);
  });

  it('accumulates six accel faces and refuses the seventh', async () => {
    const { session } = await connect();
    session.watchCalibration(true);
    await settle();

    for (let face = 0; face < CALIBRATE_FACES; face += 1) {
      await session.calibrate(CalibrateVerb.ACCEL, face);
      await settle();
      expect(session.snapshot.calibration.state?.active).toBe(true);
      expect(session.snapshot.calibration.state?.step).toBe(face);
      await runBoardFor(600);
      expect(session.snapshot.calibration.state?.facesDone).toBe(face + 1);
    }

    const complete = session.snapshot.calibration.state;
    expect(complete?.faces).toBe(0b111111);
    expect(complete?.results).toEqual([2100, -1400, 8900, 999300, 1000400, 998700]);

    // A face already banked is refused with the *session's* verb, which is the
    // accel flow's — not the request's, which is the same thing here.
    await session.calibrate(CalibrateVerb.ACCEL, 2);
    await settle();
    expect(session.snapshot.calibration.state?.status).toBe(CalibrateStatus.NO_FACE);
    expect(session.snapshot.calibration.state?.faces).toBe(0b111111);
  });

  it('refuses a second session while one is running', async () => {
    const { session } = await connect();
    await session.calibrate(CalibrateVerb.GYRO);
    await settle();

    await session.calibrate(CalibrateVerb.RC);
    await settle();
    const state = session.snapshot.calibration.state;
    expect(state?.status).toBe(CalibrateStatus.BUSY);
    expect(state?.verb).toBe(CalibrateVerb.GYRO);
  });

  it('ends a session on abort, dropping a part-finished face flow', async () => {
    const { session } = await connect();
    await session.calibrate(CalibrateVerb.ACCEL, 0);
    await settle();
    await runBoardFor(600);
    expect(session.snapshot.calibration.state?.facesDone).toBe(1);

    await session.calibrate(CalibrateVerb.ACCEL, 1);
    await settle();
    await session.calibrate(CalibrateVerb.ABORT);
    await settle();

    const state = session.snapshot.calibration.state;
    expect(state?.active).toBe(false);
    expect(state?.status).toBe(CalibrateStatus.OK);
    // Aborting an accel flow discards the faces; a gyro's would not have any.
    expect(state?.faces).toBe(0);
  });

  it('answers vbat inside the request, and refuses a pack outside 1–60 V', async () => {
    const { session } = await connect();

    await session.calibrate(CalibrateVerb.VBAT, 0, 12_600);
    await settle();
    const good = session.snapshot.calibration.state;
    expect(good?.status).toBe(CalibrateStatus.OK);
    expect(good?.verb).toBe(CalibrateVerb.VBAT);
    expect(good?.active).toBe(false);
    // The ratio is the typed number over the pin, and it is a positive number
    // rather than a constant this app decided.
    expect(good?.results[0]).toBeGreaterThan(0);

    await session.calibrate(CalibrateVerb.VBAT, 0, 500);
    await settle();
    expect(session.snapshot.calibration.state?.status).toBe(CalibrateStatus.BAD_VALUE);
  });

  it('refuses a verb this protocol does not define, before it reaches the wire', async () => {
    // The session swallows the rejection and records it beside the last
    // reading, the way every other command's failure is recorded: a panel draws
    // the error, it does not catch one. So this checks the recorded sentence
    // rather than a rejected promise.
    const { session, board } = await connect();
    const before = board.parameterValue(0);
    // A reading first, so "the previous reading stays" is a claim with
    // something to stay *from*. Without it the panel is drawing nothing, and a
    // test that asserted `null` afterwards would pass against an app that
    // wiped the reading on every refusal.
    await session.calibrate(CalibrateVerb.STATUS);
    await settle();
    expect(session.snapshot.calibration.state?.verbRaw).toBe(CALIBRATE_NO_SESSION);

    await session.calibrate(99 as CalibrateVerb);
    await settle();

    expect(session.snapshot.calibration.error).toMatch(/not a verb this protocol defines/);
    // Nothing went on the wire, so the board's session is untouched — and the
    // reading the panel was drawing is still the one it draws.
    expect(session.snapshot.calibration.state?.verbRaw).toBe(CALIBRATE_NO_SESSION);
    expect(board.parameterValue(0)).toBe(before);
  });

  it('refuses a face past six, and does not start a session for it', async () => {
    const { session } = await connect();
    await session.calibrate(CalibrateVerb.ACCEL, 6);
    await settle();

    const state = session.snapshot.calibration.state;
    expect(state?.status).toBe(CalibrateStatus.NO_FACE);
    expect(state?.active).toBe(false);
  });

  it('never writes a parameter when a calibration finishes', async () => {
    const { session, board } = await connect();
    const before = everyValue(board);
    await session.calibrate(CalibrateVerb.GYRO);
    await settle();
    await runBoardFor(600);
    expect(session.snapshot.calibration.state?.results.slice(0, 3)).toEqual([1180, -760, 430]);

    // The board's own table, index by index: unchanged. This is the property
    // the panel leans on when it says the numbers went nowhere — a board that
    // quietly wrote `gyro_bias_dps` would make that sentence false.
    expect(everyValue(board)).toEqual(before);
    expect(board.changedCount).toBe(0);
    // No write was staged, either: a calibration is a reading, not an edit.
    expect(session.snapshot.parameters.every((row) => row.edited === null)).toBe(true);
  });
});

/** Every parameter's value, in index order. `null` past the end, so this is a
 *  full-length snapshot of the board's table rather than a count. */
function everyValue(board: DemoBoard): (string | null)[] {
  return Array.from({ length: board.parameterCount }, (_, index) => board.parameterValue(index));
}

// ---- the refusals, and which verb they carry ------------------------------

describe('the armed refusal', () => {
  it('echoes the request verb rather than the session verb', async () => {
    // The one place the two differ, and the reason is in `ak_proto.c`: the gate
    // is checked in the dispatch *before* the callback runs, so `verb =
    // state.verb` never executes on that path. Every refusal inside the
    // callback reports the session's verb; this one reports the request's.
    const board = makeBoard();
    board.setArmed(true);
    const client = clientOn(board);

    const state = await client.calibrate(CalibrateVerb.GYRO);
    expect(state.status).toBe(CalibrateStatus.ARMED);
    expect(state.verbRaw).toBe(CalibrateVerb.GYRO);
  });

  it('still answers status on an armed aircraft', async () => {
    // The two verbs that cannot start anything must answer, or a client holding
    // an answer has no way to re-read it.
    const board = makeBoard();
    board.setArmed(true);
    const client = clientOn(board);

    const state = await client.calibrate(CalibrateVerb.STATUS);
    expect(state.status).toBe(CalibrateStatus.OK);
    expect(state.verbRaw).toBe(CALIBRATE_NO_SESSION);
  });
});

describe('the status sentences', () => {
  it('has a sentence for every status the protocol defines', () => {
    // A missing one would render as `undefined` on the panel, which reads as a
    // fault in the aircraft rather than in this table.
    for (let status = 0; status <= CalibrateStatus.BAD_VALUE; status += 1) {
      expect(typeof CALIBRATE_STATUS_TEXT[status as CalibrateStatus]).toBe('string');
    }
  });

  it('names the opcode the way the rail does', () => {
    // `reasonFor` builds its sentence from the opcode name passed at the call
    // site; this is the spelling the Calibration tab uses.
    expect(CALIBRATE_STATUS_TEXT[CalibrateStatus.ARMED]).toMatch(/armed/i);
  });
});

describe('a board without the opcode', () => {
  it('answers 0x7F, and the parser names it as a build that predates `calibrate`', async () => {
    // `features: 0` is a board that carries a capability word and does not claim
    // `CALIBRATE`. The dispatch answers the opcode with `0x7F`, which is the
    // status this firmware gives a command it does not implement — and the
    // parser's sentence says *that* rather than reporting a status of 127.
    const board = makeBoard({ features: 0 });
    const reply = board.feed(buildFrame(Command.CALIBRATE, Uint8Array.from([CalibrateVerb.GYRO])));
    expect(reply).not.toBeNull();
    // Byte 5 of the reply is the first payload byte: status, verb, active, …
    expect(reply![5]).toBe(UNKNOWN_COMMAND);
  });

  it('has no `calibrate` opcode when the frame is old enough to have no capability word', async () => {
    const board = makeBoard({ features: null });
    const reply = board.feed(buildFrame(Command.CALIBRATE, Uint8Array.from([CalibrateVerb.GYRO])));
    expect(reply![5]).toBe(UNKNOWN_COMMAND);
  });
});

describe('the client’s own argument handling', () => {
  // These go through the session, which records the rejection rather than
  // re-throwing it. The `RangeError` is thrown by `AerialKitClient.calibrate`
  // before a frame is built, so the board never sees any of these — which is
  // the property: a client that clamped a bad argument to a plausible one would
  // be sending a different measurement than the one it was asked for.
  it('refuses a pack voltage that is not four bytes of millivolts', async () => {
    const { session, board } = await connect();
    const before = board.parameterValue(0);

    await session.calibrate(CalibrateVerb.VBAT, 0, -1);
    await settle();
    expect(session.snapshot.calibration.error).toMatch(/four bytes of millivolts/);

    await session.calibrate(CalibrateVerb.VBAT, 0, 0x1_0000_0000);
    await settle();
    expect(session.snapshot.calibration.error).toMatch(/four bytes of millivolts/);
    expect(board.parameterValue(0)).toBe(before);
  });

  it('refuses a face that is not one byte', async () => {
    const { session } = await connect();
    await session.calibrate(CalibrateVerb.ACCEL, -1);
    await settle();
    expect(session.snapshot.calibration.error).toMatch(/the face is one byte/);
    // No reply, so no reading: the panel draws nothing rather than a session
    // that looks like it started. `null` is the honest value here and `active:
    // false` is not — "there is no session to report on" and "the board says
    // its session is stopped" are different facts, and only the second is a
    // thing a board can say.
    expect(session.snapshot.calibration.state).toBeNull();
  });
});

describe('the status text table', () => {
  it('has a sentence for every status the protocol defines', () => {
    // A missing one would render as `undefined` on the panel, which reads as a
    // fault in the aircraft rather than in this table.
    for (let status = 0; status <= CalibrateStatus.BAD_VALUE; status += 1) {
      expect(typeof CALIBRATE_STATUS_TEXT[status as CalibrateStatus]).toBe('string');
    }
  });

  // The public console client has no calibrate command yet, so there is no
  // table to hold this one to until it does.
  it.skipIf(!aerialkitFile('tools/akproto.py').includes('CALIBRATE_STATUS_NAMES'))('is the console client’s own table, character for character', () => {
    // **This is the check that fails on the next drift.** The ten sentences were
    // copied out of `firmware/tools/akproto.py`'s `CALIBRATE_STATUS_NAMES` by
    // hand, and a copy is a thing that rots: a status the console reworded, or
    // one this file got wrong on the way over — which is exactly what happened
    // to `OK`, spelled `done` here and `ok` there — would leave the app and the
    // console telling a person two different things about the same refusal.
    // Read from the Python rather than pinned to a second literal, because a
    // second literal is just another copy.
    const source = aerialkitFile('tools/akproto.py');
    const block = source.split('CALIBRATE_STATUS_NAMES = {', 2)[1]?.split('\n}', 1)[0] ?? '';
    const entries = [...block.matchAll(/CALIBRATE_([A-Z_]+):\s*((?:"[^"]*"\s*)+),/g)];
    expect(entries.length).toBe(10);

    for (const [, name, literal] of entries) {
      const status = byStatusName(name!);
      expect(
        status,
        `a status named ${name} in akproto.py that this app does not have`,
      ).toBeDefined();
      // The Python wraps long lines by concatenating adjacent string literals;
      // joining them is what makes this compare whole sentences rather than
      // whichever fragment happened to land on the first line.
      const text = [...literal!.matchAll(/"([^"]*)"/g)].map((part) => part[1]).join('');
      expect(CALIBRATE_STATUS_TEXT[status!]).toBe(text);
    }
  });

  it('is the protocol document’s table, character for character', () => {
    // The *third* record. `docs/16-protocol.md` is what somebody implementing
    // this against a different client reads, so a sentence that is right here
    // and wrong there sends them at the wrong thing — and that had already
    // happened twice, in opposite directions: the document called status 0
    // `done` where this app said `ok`, and described `IMPLAUSIBLE` as "the six
    // faces are not a plausible gravity", which is only the accelerometer's way
    // into that status; `main.c` returns it from a gyro or an RC calibration
    // too. Neither record was the authority. Both are now held to each other.
    const doc = aerialkitFile('docs/16-protocol.md');
    // The document has two `| Status | Meaning |` tables, so the one for this
    // opcode is found by the heading that introduces it rather than by the
    // header row. A heading that moves makes this fail as "no rows", which is
    // the right way round: silence would let the table drift.
    const section = doc.split("### `calibrate` — the console's four, without the waiting", 2)[1];
    expect(section, 'the calibrate section moved — this anchor needs updating').toBeDefined();
    // The section holds three more tables (the verbs, the result slots). The
    // status one is the paragraph that opens with its own header row, so the
    // walk is over one table rather than over everything the heading contains.
    const table = (section ?? '').split('\n\n').find((part) => part.startsWith('| Status | Meaning |'));
    expect(table, 'the status table left this section — this anchor needs updating').toBeDefined();
    const rows = [...(table ?? '').matchAll(/^\|\s*(\d+)\s*\|\s*(.+?)\s*\|\s*$/gm)];
    expect(rows.length).toBe(10);

    for (const [, number, text] of rows) {
      // The document bolds a status when there is a sentence to go with it, and
      // the emphasis is the document's business rather than the panel's.
      expect(CALIBRATE_STATUS_TEXT[Number(number) as CalibrateStatus]).toBe(
        text!.replace(/\*\*/g, ''),
      );
    }
  });
});
