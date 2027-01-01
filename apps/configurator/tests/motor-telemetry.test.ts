import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Command, MOTOR_ENTRY_BYTES, MOTOR_MAX, MotorFlag, MotorStatus } from '../src/protocol/constants';
import { parseMotorTelemetry, ProtocolError } from '../src/protocol/messages';
import { AerialKitClient } from '../src/protocol/client';
import { AerialKitSession } from '../src/session/aerialkit';
import { BoardLink, FakeClock, LinkTransport, makeBoard, settle } from './helpers';
import type { DemoMotorReading } from '../src/transport/demo-board';
import type { DemoBoard } from '../src/transport/demo-board';

/**
 * The motors, from the wire up.
 *
 * Three replies that put the same `0` on a screen and mean different things,
 * and keeping them apart is what this file is for:
 *
 *  - `AK_PROTO_MOTOR_NONE` — one byte. This build has no way to hear an ESC.
 *    A fact about the firmware and the board, and **the answer every firmware
 *    board in this tree gives**, because none has a DShot capture port.
 *  - A full reply with a motor's `MEASURED` flag clear — the board has the
 *    path and has never heard that ESC. Flags zero and every number zero, all
 *    of it `memset`, none of it a reading.
 *  - A full reply with `MEASURED` set and `erpm = 0` — a motor that answered,
 *    and said it is not turning. A reading, and the only one of the three that
 *    is.
 *
 * And a fourth that is not a motor fact at all: `0x7F`, the status this
 * firmware gives a command it does not implement. A build that predates
 * `motor telemetry` must not be reported to a person as a board with no ESCs.
 *
 * The fifth thing this file keeps apart is eRPM and RPM. An eRPM with no pole
 * count is a true reading of something that is not a speed, and the `RPM` flag
 * is what says which one a row is carrying.
 *
 * **One rule this file does not test, and why.** `refreshMotors` keeps the last
 * reading beside a later error rather than blanking it, and no test here drives
 * that combination: the demo board's capability word is settled at `hello` and
 * it answers every request on a microtask, so a board cannot lose the path or
 * stop answering while the link stays up. A test for it would have to be built
 * out of a board that does not exist. The two failure paths that do exist are
 * driven instead — the old board that answers `0x7F`, and the closed link — and
 * both are below.
 */

const STALE_AFTER = 2000;
const MOTOR_POLL_MS = 200;

interface Built {
  session: AerialKitSession;
  board: DemoBoard;
  link: BoardLink;
  clock: FakeClock;
}

async function connect(
  options: {
    features?: number | null;
    motors?: readonly DemoMotorReading[] | null;
    motorPoles?: number;
  } = {},
): Promise<Built> {
  const clock = new FakeClock();
  const board = makeBoard({
    ...(options.features === undefined ? {} : { features: options.features }),
    ...(options.motors === undefined ? {} : { motors: options.motors }),
    ...(options.motorPoles === undefined ? {} : { motorPoles: options.motorPoles }),
  });
  const link = new BoardLink(board);
  const session = new AerialKitSession(new LinkTransport(link), {
    now: clock.now,
    staleAfterMs: STALE_AFTER,
    // The status poll never fires on its own here. The motor poll does, at the
    // interval the shipped default uses, and a test moves it with
    // `advanceTimersByTime` — the interval is the *page's* timer, not this
    // board's clock, so the two are advanced by different calls.
    pollMs: 1_000_000,
    motorPollMs: MOTOR_POLL_MS,
  });
  await session.open();
  await session.refresh();
  return { session, board, link, clock };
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

/** One `motor telemetry` payload, written by hand. A hand-built frame is the
 *  point: the parser's job is field offsets, and a payload produced by the same
 *  code under test would agree with it about a wrong offset. */
function payload(options: {
  status?: number;
  count?: number;
  poles?: number;
  motors: ReadonlyArray<{
    flags?: number;
    erpm?: number;
    rpm?: number;
    temperature?: number;
    maxTemperature?: number;
    millivolts?: number;
    milliamps?: number;
    packets?: number;
    invalid?: number;
  }>;
}): Uint8Array {
  const count = options.count ?? options.motors.length;
  const out = new Uint8Array(3 + options.motors.length * MOTOR_ENTRY_BYTES);
  let at = 0;
  out[at++] = options.status ?? MotorStatus.OK;
  out[at++] = count;
  out[at++] = options.poles ?? 14;
  for (const motor of options.motors) {
    out[at++] = motor.flags ?? 0;
    writeU32(out, at, motor.erpm ?? 0);
    at += 4;
    writeU32(out, at, motor.rpm ?? 0);
    at += 4;
    out[at++] = motor.temperature ?? 0;
    out[at++] = motor.maxTemperature ?? 0;
    writeU16(out, at, motor.millivolts ?? 0);
    at += 2;
    writeU16(out, at, motor.milliamps ?? 0);
    at += 2;
    writeU16(out, at, motor.packets ?? 0);
    at += 2;
    writeU16(out, at, motor.invalid ?? 0);
    at += 2;
  }
  return out;
}

function writeU16(out: Uint8Array, at: number, value: number): void {
  out[at] = value & 0xff;
  out[at + 1] = (value >> 8) & 0xff;
}

function writeU32(out: Uint8Array, at: number, value: number): void {
  out[at] = value & 0xff;
  out[at + 1] = (value >> 8) & 0xff;
  out[at + 2] = (value >> 16) & 0xff;
  out[at + 3] = (value >> 24) & 0xff;
}

describe('the reply, field by field', () => {
  it('reads every field at the offset the wire puts it at', () => {
    const parsed = parseMotorTelemetry(
      payload({
        poles: 14,
        motors: [
          {
            flags:
              MotorFlag.MEASURED |
              MotorFlag.RPM |
              MotorFlag.TEMPERATURE |
              MotorFlag.VOLTAGE |
              MotorFlag.CURRENT,
            erpm: 123_456,
            // Seven distinct numbers, so a field read from its neighbour's
            // bytes is a failing assertion rather than a coincidence. eRPM and
            // rpm differ by more than the pole arithmetic would explain, which
            // is deliberate: the parser must not be doing that arithmetic.
            rpm: 17_636,
            temperature: 31,
            maxTemperature: 47,
            millivolts: 16_400,
            milliamps: 4_321,
            packets: 251,
            invalid: 3,
          },
        ],
      }),
    );

    expect(parsed.status).toBe(MotorStatus.OK);
    expect(parsed.count).toBe(1);
    expect(parsed.poles).toBe(14);
    const motor = parsed.motors[0]!;
    expect(motor.index).toBe(0);
    expect(motor.measured).toBe(true);
    expect(motor.erpm).toBe(123_456);
    expect(motor.rpm).toBe(17_636);
    expect(motor.temperature).toBe(31);
    expect(motor.maxTemperature).toBe(47);
    expect(motor.millivolts).toBe(16_400);
    expect(motor.milliamps).toBe(4_321);
    expect(motor.packets).toBe(251);
    expect(motor.invalid).toBe(3);
    // Four motors' entries are far enough apart that reading one entry's
    // millivolts out of the previous entry's tail is possible; this is the
    // check that it is not happening.
    expect(motor.flagNames).toEqual([
      'measured',
      'rpm',
      'temperature',
      'voltage',
      'current',
    ]);
  });

  it('carries four motors, each at its own index', () => {
    const parsed = parseMotorTelemetry(
      payload({
        motors: [
          { flags: MotorFlag.MEASURED, erpm: 1_000 },
          { flags: MotorFlag.MEASURED, erpm: 2_000 },
          { flags: MotorFlag.MEASURED, erpm: 3_000 },
          { flags: MotorFlag.MEASURED, erpm: 4_000 },
        ],
      }),
    );
    expect(parsed.motors.map((motor) => motor.erpm)).toEqual([1_000, 2_000, 3_000, 4_000]);
    expect(parsed.motors.map((motor) => motor.index)).toEqual([0, 1, 2, 3]);
  });

  it('reports a field as absent, not zero, when its flag is clear', () => {
    // Every number here is a plausible-looking non-zero, and every flag is
    // clear. The flags are the authority: a temperature with no `TEMPERATURE`
    // bit is not a temperature, and reading it anyway would put a number on a
    // screen that the board never claimed.
    const parsed = parseMotorTelemetry(
      payload({
        motors: [
          {
            flags: 0,
            erpm: 99_999,
            rpm: 99_999,
            temperature: 99,
            maxTemperature: 99,
            millivolts: 99_999,
            milliamps: 99_999,
          },
        ],
      }),
    );
    const motor = parsed.motors[0]!;
    expect(motor.measured).toBe(false);
    expect(motor.rpm).toBeNull();
    expect(motor.temperature).toBeNull();
    expect(motor.maxTemperature).toBeNull();
    expect(motor.millivolts).toBeNull();
    expect(motor.milliamps).toBeNull();
    // eRPM is carried on the strength of `MEASURED` and not of a flag of its
    // own, so it is a number here — and `measured` is the thing that says
    // whether to believe it.
    expect(motor.erpm).toBe(99_999);
  });

  it('refuses a motor count past what the protocol allows', () => {
    // Reading on would take the next entry's flags for this one's, and so on to
    // the end of the payload. A count the firmware cannot have written is a
    // broken frame, not a frame with more motors in it.
    const tooMany = payload({
      motors: new Array<{ flags: number }>(MOTOR_MAX + 1).fill({ flags: MotorFlag.MEASURED }),
    });
    expect(() => parseMotorTelemetry(tooMany)).toThrow(/at most 4/);
  });

  it('refuses a reply that stops in the middle of an entry', () => {
    // status, count, poles, then one entry's flags and half its eRPM.
    const truncated = new Uint8Array([MotorStatus.OK, 1, 14, MotorFlag.MEASURED, 0x40, 0xe2]);
    expect(() => parseMotorTelemetry(truncated)).toThrow(ProtocolError);
    expect(() => parseMotorTelemetry(truncated)).toThrow(/motor 0/);
  });
});

describe('no telemetry path, and telemetry that has never been heard', () => {
  it('stops at the status byte when the build has no telemetry path', () => {
    const parsed = parseMotorTelemetry(new Uint8Array([MotorStatus.NONE]));

    expect(parsed.status).toBe(MotorStatus.NONE);
    // Empty rather than four zeroes. Four entries of zeroes is what a board
    // with four stopped motors writes, and this board cannot write that.
    expect(parsed.count).toBe(0);
    expect(parsed.poles).toBe(0);
    expect(parsed.motors).toEqual([]);
  });

  it('refuses anything after that one byte', () => {
    // The firmware's own rule is that this reply is one byte and stops. Bytes
    // after it are a claim about hardware this board does not have, and reading
    // them would be this app believing a stream it has decided to believe
    // nothing about.
    const padded = new Uint8Array([MotorStatus.NONE, 0, 0]);
    expect(() => parseMotorTelemetry(padded)).toThrow(/carried 3/);
  });

  it('refuses a status that is neither of the two the firmware defines', () => {
    expect(() => parseMotorTelemetry(new Uint8Array([7]))).toThrow(/status 7/);
  });

  it('reads a motor the board has never heard as unmeasured, not as stopped', () => {
    const parsed = parseMotorTelemetry(
      payload({
        poles: 14,
        motors: [{ flags: 0 }, { flags: MotorFlag.MEASURED, erpm: 90_000 }],
      }),
    );

    expect(parsed.status).toBe(MotorStatus.OK);
    expect(parsed.count).toBe(2);
    const unheard = parsed.motors[0]!;
    const turning = parsed.motors[1]!;
    // The whole point of the flag: both of these are `0` somewhere on the
    // screen, and only the bit says which row is which.
    expect(unheard.measured).toBe(false);
    expect(unheard.erpm).toBe(0);
    expect(turning.measured).toBe(true);
    expect(turning.erpm).toBe(90_000);
  });

  it('reads a motor that answered "not turning" as a measured zero', () => {
    const parsed = parseMotorTelemetry(
      payload({ motors: [{ flags: MotorFlag.MEASURED, erpm: 0 }] }),
    );
    const motor = parsed.motors[0]!;
    // Measured, and zero. Nothing on the screen distinguishes this from the
    // unmeasured row above except the flag, which is exactly the design.
    expect(motor.measured).toBe(true);
    expect(motor.erpm).toBe(0);
  });

  it('gets that answer from the demo board when it is configured without a path', async () => {
    const { session } = await connect({ motors: null });
    await session.refreshMotors();
    expect(session.snapshot.motors.state?.status).toBe(MotorStatus.NONE);
    expect(session.snapshot.motors.state?.motors).toEqual([]);
  });
});

describe('a pole count of zero', () => {
  it('clears the RPM flag, so rpm is absent rather than a guess', () => {
    const parsed = parseMotorTelemetry(
      payload({
        poles: 0,
        // The board wrote `MEASURED` and left `RPM` clear, which is what it
        // must do when it has not been told the pole count: an eRPM is a true
        // reading of something that is not a speed, and multiplying it by a
        // guessed fourteen is the division this app refuses to do.
        motors: [{ flags: MotorFlag.MEASURED, erpm: 120_000, rpm: 0 }],
      }),
    );
    expect(parsed.poles).toBe(0);
    expect(parsed.motors[0]!.rpm).toBeNull();
    expect(parsed.motors[0]!.erpm).toBe(120_000);
  });

  it('is what the demo board reports when it was told nothing', async () => {
    const { session } = await connect({ motorPoles: 0 });
    await session.refreshMotors();
    const state = session.snapshot.motors.state!;

    expect(state.poles).toBe(0);
    expect(state.count).toBeGreaterThan(0);
    for (const motor of state.motors) {
      expect(motor.measured).toBe(true);
      expect(motor.rpm).toBeNull();
      expect(motor.erpm).toBeGreaterThan(0);
    }
  });

  it('leaves RPM a number when the board does know its pole count', async () => {
    const { session } = await connect({ motorPoles: 14 });
    await session.refreshMotors();
    const state = session.snapshot.motors.state!;

    expect(state.poles).toBe(14);
    for (const motor of state.motors) {
      expect(motor.rpm).not.toBeNull();
      // The board is the only party that knows the poles, so the board is the
      // one that divides. `erpm / (poles / 2)`, to within the rounding.
      expect(motor.rpm).toBe(Math.round((motor.erpm * 2) / 14));
    }
  });
});

describe('an old board', () => {
  it('answers 0x7F, and that is told apart from a board with no ESCs', async () => {
    // `features: null` is a board whose hello ends before the capability word.
    // It answers `motor telemetry` the way the firmware answers any command it
    // does not have: correlated, with one byte, 0x7F.
    const client = clientOn(makeBoard({ features: null }));
    await expect(client.motorTelemetry()).rejects.toThrow(ProtocolError);
    await expect(client.motorTelemetry()).rejects.toThrow(/predates `motor telemetry`/);
  });

  it('surfaces it as an error, not as a reading about hardware', async () => {
    const { session } = await connect({ features: null });
    await session.refreshMotors();

    const motors = session.snapshot.motors;
    // Null, not a `NONE` state. A board that does not implement the command has
    // said nothing about whether it has a telemetry path, and reporting that
    // byte as "no motor telemetry" would be this app turning "I do not know"
    // into a hardware fact.
    expect(motors.state).toBeNull();
    expect(motors.error).toMatch(/0x7F/);
    expect(motors.failed).toBe(1);
  });

  it('is never asked at all, because the capability word says so', async () => {
    // `features: null` is the old board; a board that sent a word without the
    // bit is a board that answered the question "no". Either way the poll is
    // not worth five round trips a second.
    const { session } = await connect({ features: null });
    session.watchMotors(true);

    // Refused, and said so rather than silently doing nothing.
    expect(session.snapshot.motors.watching).toBe(false);
    await settle();
    vi.advanceTimersByTime(MOTOR_POLL_MS * 5);
    await settle();
    expect(session.snapshot.motors.polls).toBe(0);
    expect(session.snapshot.motors.failed).toBe(0);
  });
});

describe('the session polls it, and only while someone is looking', () => {
  it('never queues a second ask behind a slow board', async () => {
    const { session, link } = await connect();
    const SLOW_MS = MOTOR_POLL_MS * 2.5;
    const write = link.write.bind(link);
    let asked = 0;
    link.write = (bytes) => {
      if (bytes[3] === Command.MOTOR_TELEMETRY) asked += 1;
      setTimeout(() => write(bytes), SLOW_MS);
    };

    session.watchMotors(true);
    await vi.advanceTimersByTimeAsync(MOTOR_POLL_MS * 40);
    const answered = session.snapshot.motors.polls;
    expect(answered).toBeGreaterThan(5);

    session.watchMotors(false);
    await vi.advanceTimersByTimeAsync(MOTOR_POLL_MS * 100);
    // Only the one already on the wire is left to arrive.
    expect(session.snapshot.motors.polls - answered).toBeLessThanOrEqual(1);
    expect(asked).toBe(session.snapshot.motors.polls);
  });

  it('asks immediately when watching starts, then on the interval', async () => {
    const { session } = await connect();
    expect(session.snapshot.motors.watching).toBe(false);
    expect(session.snapshot.motors.polls).toBe(0);

    session.watchMotors(true);
    expect(session.snapshot.motors.watching).toBe(true);
    // The first ask is immediate, so a tab opening onto a blank table fills on
    // the first round trip rather than after a poll interval.
    await settle();
    expect(session.snapshot.motors.polls).toBe(1);
    expect(session.snapshot.motors.state).not.toBeNull();

    vi.advanceTimersByTime(MOTOR_POLL_MS);
    await settle();
    expect(session.snapshot.motors.polls).toBe(2);

    // One interval at a time, each answered: an ask still on the wire is not
    // repeated.
    await vi.advanceTimersByTimeAsync(MOTOR_POLL_MS * 3);
    await settle();
    expect(session.snapshot.motors.polls).toBe(5);
  });

  it('stops when watching stops, and keeps the last reading', async () => {
    const { session } = await connect();
    session.watchMotors(true);
    await settle();
    const polls = session.snapshot.motors.polls;

    session.watchMotors(false);
    expect(session.snapshot.motors.watching).toBe(false);
    vi.advanceTimersByTime(MOTOR_POLL_MS * 10);
    await settle();
    // Not one more. The motor poll is a third exchange on a link that also
    // carries the parameter table and the receiver, and a page that went on
    // asking for a tab nobody has open would make both look slow for no
    // visible reason.
    expect(session.snapshot.motors.polls).toBe(polls);
    // The reading stays, with its age. What a person sees when they come back
    // is the last answer and how old it is — which is the number that matters
    // before putting a hand near a prop.
    expect(session.snapshot.motors.state).not.toBeNull();
    expect(session.snapshot.motors.atMs).not.toBeNull();
  });

  it('is idempotent, so a view cannot double its own polling', async () => {
    const { session } = await connect();
    session.watchMotors(true);
    session.watchMotors(true);
    session.watchMotors(true);
    await settle();
    vi.advanceTimersByTime(MOTOR_POLL_MS);
    await settle();
    // One immediate ask plus one interval. Three overlapping intervals would
    // make this 4 or more.
    expect(session.snapshot.motors.polls).toBe(2);
  });

  it('clears the reading when the link closes, and says why', async () => {
    const { session, link } = await connect();
    session.watchMotors(true);
    await settle();
    expect(session.snapshot.motors.state).not.toBeNull();

    link.hangUp('the cable was pulled');
    await settle();
    // A speed from a closed port is a reading of motors this app is no longer
    // hearing. A frozen "0 rpm" is exactly what a person checks before putting
    // a hand near a prop, and it is the one number that must not be left
    // standing after the link that carried it is gone.
    expect(session.snapshot.motors.state).toBeNull();
    expect(session.snapshot.motors.watching).toBe(false);
    expect(session.snapshot.motors.error).toMatch(/cable was pulled/);
  });

  it('writes only the first failure of a run to the log', async () => {
    // Every poll earns a `0x7F`, which is the shape a board too old to answer
    // has: the link stays up and nothing else goes wrong.
    const { session } = await connect({ features: null });
    session.watchMotors(true);
    await session.refreshMotors();
    await settle();
    const logged = session.snapshot.events.length;
    expect(session.snapshot.motors.failed).toBe(1);

    for (let i = 0; i < 5; i += 1) await session.refreshMotors();
    await settle();
    // Every failed poll is counted, so a link dropping every other exchange is
    // visible rather than merely slow.
    expect(session.snapshot.motors.failed).toBe(6);
    // But only the first of the run is written down: at five polls a second an
    // unreachable board would otherwise bury the log it is written into.
    expect(session.snapshot.events.length).toBe(logged);
  });
});
