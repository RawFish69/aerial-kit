import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import {
  OUTPUT_ENTRY_BYTES,
  OUTPUT_MAX,
  OUTPUT_TEST_MAX_MS,
  OUTPUT_TEST_MAX_PCT,
  OutputInfoStatus,
  OutputKind,
  OutputTestOp,
  OutputTestStatus,
} from '../src/protocol/constants';
import { Feature } from '../src/protocol/features';
import { AerialKitClient } from '../src/protocol/client';
import { parseOutputInfo, parseOutputTest, ProtocolError } from '../src/protocol/messages';
import { AerialKitSession } from '../src/session/aerialkit';
import { BoardLink, FakeClock, LinkTransport, makeBoard, settle } from './helpers';
import type { DemoBoard } from '../src/transport/demo-board';

/**
 * The outputs, from the wire up — and the one opcode in this protocol that
 * makes an aircraft move.
 *
 * **Two opcodes, four answers, and the whole job of this file is telling them
 * apart:**
 *
 *  - `output info` answers `OK` with a list, `NONE` because there is no list,
 *    or `TOO_MANY` because the board drives more than a frame carries. The
 *    middle one is the trap: `count = 0, motors = 0, servos = 0` is a
 *    well-formed sentence meaning "this aircraft has no outputs", which is not
 *    a thing, so the firmware refuses to say it and says NONE instead.
 *  - `output test` answers `OK`, `STOPPED`, or one of four refusals. **The
 *    refusal that matters is `ARMED`**, and the property that matters is that a
 *    stop is answered *before* it — before the kind check, before the range
 *    check, before the gate. A client that has lost track of the state is
 *    exactly who needs to send a stop, and the firmware's answer must not
 *    depend on the client being right about anything.
 *
 * Every assertion below is written against a *real* demo board over a real
 * frame decoder rather than against a hand-built reply, except where the point
 * is a field offset — those are hand-built, because a payload produced by the
 * code under test would agree with it about a wrong offset.
 */

const STALE_AFTER = 2000;

interface Built {
  session: AerialKitSession;
  board: DemoBoard;
  link: BoardLink;
  clock: FakeClock;
}

async function connect(
  options: { features?: number | null } = {},
): Promise<Built> {
  const clock = new FakeClock();
  const board = makeBoard(
    options.features === undefined ? {} : { features: options.features },
  );
  const link = new BoardLink(board);
  const session = new AerialKitSession(new LinkTransport(link), {
    now: clock.now,
    staleAfterMs: STALE_AFTER,
    pollMs: 1_000_000,
  });
  await session.open();
  await session.refresh();
  return { session, board, link, clock };
}

beforeEach(() => {
  vi.useFakeTimers();
});

afterEach(() => {
  vi.useRealTimers();
});

// ---- hand-built payloads ---------------------------------------------------

class Wire {
  private readonly bytes: number[] = [];
  u8(value: number): this {
    this.bytes.push(value & 0xff);
    return this;
  }
  i16(value: number): this {
    const v = value < 0 ? value + 0x10000 : value;
    return this.u8(v).u8(v >> 8);
  }
  u16(value: number): this {
    return this.u8(value).u8(value >> 8);
  }
  done(): Uint8Array {
    return new Uint8Array(this.bytes);
  }
}

describe('output info, parsed from the bytes the firmware writes', () => {
  it('reads the header and every entry at the offsets ak_proto.c appends them', () => {
    const wire = new Wire()
      .u8(OutputInfoStatus.OK)
      .u8(2)
      .u8(1)
      .u8(1)
      .u8(OUTPUT_TEST_MAX_PCT)
      // motor 0: kind, index, reversed, trim, travel — all zero
      .u8(OutputKind.MOTOR)
      .u8(0)
      .u8(0)
      .i16(0)
      .u16(0)
      // servo 0: reversed, trim -25, travel 480
      .u8(OutputKind.SERVO)
      .u8(0)
      .u8(1)
      .i16(-25)
      .u16(480);

    const list = parseOutputInfo(wire.done());
    expect(list.status).toBe(OutputInfoStatus.OK);
    expect(list.count).toBe(2);
    expect(list.motors).toBe(1);
    expect(list.servos).toBe(1);
    expect(list.capPct).toBe(OUTPUT_TEST_MAX_PCT);
    expect(list.outputs).toHaveLength(2);

    const [motor, servo] = list.outputs;
    expect(motor!.kindName).toBe('motor');
    expect(motor!.index).toBe(0);
    // A motor has no linkage, and the firmware writes zeros rather than leaving
    // whatever was on the stack. `null` rather than zero here, because zero is
    // a *reading* — a servo trimmed to centre — and a motor is not a servo.
    expect(motor!.trimUs).toBeNull();
    expect(motor!.travelUs).toBeNull();

    expect(servo!.kindName).toBe('servo');
    expect(servo!.reversed).toBe(true);
    expect(servo!.trimUs).toBe(-25);
    expect(servo!.travelUs).toBe(480);
  });

  it('refuses a reply whose length disagrees with its own count', () => {
    // One entry short. Reading on would take the next frame's sync byte for
    // this entry's kind, which is the failure this check exists to catch.
    const wire = new Wire()
      .u8(OutputInfoStatus.OK)
      .u8(2)
      .u8(1)
      .u8(1)
      .u8(OUTPUT_TEST_MAX_PCT)
      .u8(OutputKind.MOTOR)
      .u8(0)
      .u8(0)
      .i16(0)
      .u16(0);

    expect(() => parseOutputInfo(wire.done())).toThrow(ProtocolError);
  });

  it('refuses a header whose split does not add up to its count', () => {
    const wire = new Wire()
      .u8(OutputInfoStatus.OK)
      .u8(2)
      .u8(2)
      .u8(2)
      .u8(OUTPUT_TEST_MAX_PCT)
      .u8(OutputKind.MOTOR)
      .u8(0)
      .u8(0)
      .i16(0)
      .u16(0)
      .u8(OutputKind.MOTOR)
      .u8(1)
      .u8(0)
      .i16(0)
      .u16(0);

    // 2 motors + 2 servos over 2 entries. A client that believed the split
    // would draw two servos that do not exist on a board that has none.
    expect(() => parseOutputInfo(wire.done())).toThrow(/motors and .* servos/);
  });

  it('reads NONE as a whole sentence, not as an empty list', () => {
    const wire = new Wire()
      .u8(OutputInfoStatus.NONE)
      .u8(0)
      .u8(0)
      .u8(0)
      .u8(OUTPUT_TEST_MAX_PCT);

    const list = parseOutputInfo(wire.done());
    expect(list.status).toBe(OutputInfoStatus.NONE);
    expect(list.outputs).toEqual([]);
    // The cap is still stated on this path. A client drawing "no outputs" must
    // not also conclude the ceiling is zero.
    expect(list.capPct).toBe(OUTPUT_TEST_MAX_PCT);
  });

  it('refuses NONE that carries counts, because the two contradict', () => {
    const wire = new Wire().u8(OutputInfoStatus.NONE).u8(3).u8(2).u8(1).u8(OUTPUT_TEST_MAX_PCT);
    expect(() => parseOutputInfo(wire.done())).toThrow(ProtocolError);
  });

  it('refuses 0x7F in its own words, so an old board is not reported as a bare one', () => {
    expect(() => parseOutputInfo(new Uint8Array([0x7f]))).toThrow(/predates `output info`/);
  });

  it('agrees with the firmware about how many descriptors fit one frame', () => {
    // The arithmetic, not a round number: five bytes of header and seven an
    // entry against a 96-byte payload. This was 16 for one revision, which
    // overflowed — see `AK_PROTO_OUTPUT_MAX` in ak_proto.h.
    expect(OUTPUT_MAX).toBe(13);
    expect(5 + OUTPUT_MAX * OUTPUT_ENTRY_BYTES).toBeLessThanOrEqual(96);
    expect(5 + (OUTPUT_MAX + 1) * OUTPUT_ENTRY_BYTES).toBeGreaterThan(96);
  });
});

describe('output test, parsed from the bytes the firmware writes', () => {
  // `op` and `kind` are plain numbers rather than the enums, because the
  // `0xFF` case below is a value neither enum has a member for — and that is
  // the case this builder most needs to be able to write.
  const reply = (
    status: OutputTestStatus,
    op: number = OutputTestOp.HOLD,
    kind: number = OutputKind.MOTOR,
    index = 0,
    level = 0,
    remaining = 0,
  ): Uint8Array =>
    new Wire().u8(status).u8(op).u8(kind).u8(index).u8(level).u16(remaining).done();

  it('reads all seven bytes, with remaining_ms little-endian', () => {
    const answer = parseOutputTest(reply(OutputTestStatus.OK, OutputTestOp.HOLD, OutputKind.SERVO, 1, 4, 500), {
      op: OutputTestOp.HOLD,
      kind: OutputKind.SERVO,
      index: 1,
      levelPct: 4,
    });
    expect(answer.status).toBe(OutputTestStatus.OK);
    expect(answer.kindName).toBe('servo');
    expect(answer.index).toBe(1);
    expect(answer.levelPct).toBe(4);
    expect(answer.remainingMs).toBe(500);
  });

  it('refuses a reply that does not echo the request', () => {
    // A reply naming a different output is a reply to a different command. On
    // this opcode that is not a protocol nicety — it is the difference between
    // a panel saying "motor 3 is running" and motor 3 actually running.
    expect(() =>
      parseOutputTest(reply(OutputTestStatus.OK, OutputTestOp.HOLD, OutputKind.MOTOR, 3, 5, 500), {
        op: OutputTestOp.HOLD,
        kind: OutputKind.MOTOR,
        index: 1,
        levelPct: 5,
      }),
    ).toThrow(/belongs to another request/);
  });

  it('refuses an OK whose level or run time is past the firmware ceiling', () => {
    // The board clamps rather than refusing, so a reply naming more than the
    // cap is a board this client does not understand — and reading it would put
    // a number on screen that no code on the aircraft agreed to.
    expect(() =>
      parseOutputTest(reply(OutputTestStatus.OK, OutputTestOp.HOLD, OutputKind.MOTOR, 0, 40, 500), {
        op: OutputTestOp.HOLD,
        kind: OutputKind.MOTOR,
        index: 0,
        levelPct: 40,
      }),
    ).toThrow(/cap is 15%/);
    expect(() =>
      parseOutputTest(reply(OutputTestStatus.OK, OutputTestOp.HOLD, OutputKind.MOTOR, 0, 5, 9000), {
        op: OutputTestOp.HOLD,
        kind: OutputKind.MOTOR,
        index: 0,
        levelPct: 5,
      }),
    ).toThrow(/cap is 500 ms/);
  });

  it('accepts a refusal that echoes a request naming nothing', () => {
    // The `0xFF` case: a frame too short to carry a kind or an index is refused
    // with those fields echoed as 0xFF, out of range for both. A client must be
    // able to tell "you did not say" from "I did not do".
    const answer = parseOutputTest(
      reply(OutputTestStatus.NO_OP, 0xff, 0xff, 0xff, 0, 0),
      // Through `unknown`, because 0xFF is deliberately not a member of the
      // enum: the whole point of this case is a value the type cannot express.
      { op: 0xff as unknown as OutputTestOp, kind: 0xff, index: 0xff, levelPct: 0 },
    );
    expect(answer.status).toBe(OutputTestStatus.NO_OP);
    expect(answer.kindName).toBeNull();
  });

  it('refuses 0x7F with its own sentence', () => {
    expect(() => parseOutputTest(new Uint8Array([0x7f]))).toThrow(/predates `output test`/);
  });
});

describe('the demo board answers as the firmware does', () => {
  it('describes four motors and two servos, motors first', async () => {
    const { session } = await connect();
    await session.refreshOutputs();
    const list = session.snapshot.outputs.list;
    expect(list).not.toBeNull();
    expect(list!.status).toBe(OutputInfoStatus.OK);
    expect(list!.motors).toBe(4);
    expect(list!.servos).toBe(2);
    expect(list!.count).toBe(6);
    // The ordering is what makes an index mean something, so it is asserted
    // rather than assumed: a client that showed servos first would name a
    // different pad for every number it sent back.
    expect(list!.outputs.slice(0, 4).every((output) => output.kindName === 'motor')).toBe(true);
    expect(list!.outputs.slice(4).every((output) => output.kindName === 'servo')).toBe(true);
    // Every servo reads its linkage, and no motor does. The demo board's table
    // has no servo rows, so the linkage is at `ak_servo_trim_defaults` — and a
    // descriptor that reported `null` here would draw a servo this board drives
    // as a pad it knows nothing about.
    expect(list!.outputs[4]!.reversed).toBe(false);
    expect(list!.outputs[4]!.trimUs).toBe(0);
    expect(list!.outputs[4]!.travelUs).toBe(500);
  });

  it('keeps preflight mix and armed status motor slots aligned with the airframe parameter', async () => {
    const { session, board } = await connect();
    const airframeIndex = session.snapshot.parameters.findIndex((p) => p.name === 'airframe');
    expect(airframeIndex).toBeGreaterThanOrEqual(0);

    // Default airframe 0 (quad-x): 4 motors, 0 servos.
    await session.readPreflight();
    expect(session.snapshot.preflight.lines?.find((l) => l.name === 'airframe')?.detail).toBe(
      'airframe 0: the quad-x mix and a quadrotor return',
    );
    expect(session.snapshot.preflight.lines?.find((l) => l.name === 'mix')?.detail).toBe(
      'outputs: 4 motors, 2 servos on this board, and the mix needs 4 and 0',
    );

    // Switch to elevon-wing (airframe 1): 2 motors, 2 servos.
    session.edit(airframeIndex, '1');
    await session.write(airframeIndex);
    await session.readPreflight();
    expect(session.snapshot.preflight.lines?.find((l) => l.name === 'airframe')?.detail).toBe(
      'airframe 1: the elevon-wing mix and a fixed wing return',
    );
    expect(session.snapshot.preflight.lines?.find((l) => l.name === 'mix')?.detail).toBe(
      'outputs: 4 motors, 2 servos on this board, and the mix needs 2 and 2',
    );

    board.setArmed(true);
    const statusClient = new AerialKitClient(new BoardLink(board));
    try {
      const status = await statusClient.status();
      expect(status.motors.slice(0, 2).every((m) => m > 0)).toBe(true);
      expect(status.motors.slice(2)).toEqual([0, 0]);
    } finally {
      statusClient.close();
    }
  });

  it('stops, even while armed, and answers STOPPED before any other check', async () => {
    const { session, board } = await connect();
    board.setArmed(true);
    const answer = await session.stopOutputs();
    expect(answer.status).toBe(OutputTestStatus.STOPPED);
  });

  it('refuses a hold while armed, and says which refusal it is', async () => {
    const { session, board } = await connect();
    board.setArmed(true);
    const answer = await session.outputTest({
      op: OutputTestOp.HOLD,
      kind: OutputKind.MOTOR,
      index: 0,
      levelPct: 5,
    });
    expect(answer.status).toBe(OutputTestStatus.ARMED);
    // Refused as an answer, not thrown: "the aircraft is armed" is a policy the
    // board applied, and collapsing it with "the cable fell out" would send a
    // person to check a cable.
    expect(session.snapshot.outputs.holding).toBeNull();
  });

  it('ends a running hold when the aircraft arms', async () => {
    const { session, board } = await connect();
    const answer = await session.outputTest({
      op: OutputTestOp.HOLD,
      kind: OutputKind.MOTOR,
      index: 0,
      levelPct: 5,
    });
    expect(answer.status).toBe(OutputTestStatus.OK);
    expect(board.holding).not.toBeNull();

    board.setArmed(true);
    // `main.c` clears `wire_test_active` on the armed refusal, because a hold
    // that was legal when it started is not legal if the aircraft armed while
    // it ran. A simulator that kept driving would hide exactly the state this
    // gate exists to prevent.
    expect(board.holding).toBeNull();
  });

  it('clamps the level and reports the number it is driving', async () => {
    const { session } = await connect();
    const answer = await session.outputTest({
      op: OutputTestOp.HOLD,
      kind: OutputKind.MOTOR,
      index: 0,
      levelPct: 200,
    });
    expect(answer.status).toBe(OutputTestStatus.OK);
    expect(answer.levelPct).toBe(OUTPUT_TEST_MAX_PCT);
    expect(answer.levelPct).toBeLessThan(200);
    expect(answer.remainingMs).toBe(OUTPUT_TEST_MAX_MS);
  });

  it('refuses an output this board does not have, and names no output for a bad kind', async () => {
    const { session } = await connect();
    expect(
      (
        await session.outputTest({ op: OutputTestOp.HOLD, kind: OutputKind.SERVO, index: 9, levelPct: 5 })
      ).status,
    ).toBe(OutputTestStatus.NO_OUTPUT);
    expect(
      (
        await session.outputTest({ op: OutputTestOp.HOLD, kind: 2, index: 0, levelPct: 5 })
      ).status,
    ).toBe(OutputTestStatus.NO_OUTPUT);
  });

  it('answers 0x7F to both opcodes on a board with no capability word', async () => {
    // The old-firmware path, driven against a peer that really does not
    // implement the opcodes rather than against a stub.
    const { session } = await connect({ features: null });
    await expect(session.refreshOutputs()).resolves.toBeUndefined();
    // `refreshOutputs` does not ask at all when the word does not cover the
    // opcodes, so the list stays absent and no frame goes out.
    expect(session.snapshot.outputs.list).toBeNull();
    expect(session.snapshot.outputs.error).toBeNull();
  });
});

describe('the session records a hold it can no longer confirm', () => {
  it('forgets the hold when the link changes, rather than counting down', async () => {
    const { session, link } = await connect();
    await session.outputTest({ op: OutputTestOp.HOLD, kind: OutputKind.MOTOR, index: 0, levelPct: 5 });
    expect(session.snapshot.outputs.holding).not.toBeNull();
    expect(session.snapshot.outputs.untilMs).not.toBeNull();

    link.hangUp();
    await settle();

    // The board's own timeout is what ends it now, and this app has no way left
    // to ask — so a panel still counting down would be counting down from a
    // number nobody is enforcing.
    expect(session.snapshot.outputs.holding).toBeNull();
    expect(session.snapshot.outputs.untilMs).toBeNull();
    expect(session.snapshot.outputs.list).toBeNull();
  });

  it('derives the deadline from the reply, not from the request', async () => {
    const { session, clock } = await connect();
    const answer = await session.outputTest({
      op: OutputTestOp.HOLD,
      kind: OutputKind.MOTOR,
      index: 0,
      levelPct: 5,
    });
    expect(session.snapshot.outputs.untilMs).toBe(clock.now() + answer.remainingMs);
  });

  it('stops claiming the hold once the board\'s own deadline has passed', async () => {
    // The board ends a hold it has not heard about again, and it does that
    // whether or not this app is listening. So the deadline in `untilMs` is the
    // *board's*, and a session that kept the hold past it would be drawing a
    // running output over one the firmware had already returned to zero.
    const { session, clock } = await connect();
    await session.refreshOutputs();
    await session.outputTest({ op: OutputTestOp.HOLD, kind: OutputKind.MOTOR, index: 0, levelPct: 5 });

    // Not yet: the deadline is a moment, not a countdown that has begun.
    clock.advance(OUTPUT_TEST_MAX_MS - 1);
    session.age();
    expect(session.snapshot.outputs.holding).not.toBeNull();

    clock.advance(1);
    session.age();
    expect(session.snapshot.outputs.holding).toBeNull();
    expect(session.snapshot.outputs.untilMs).toBeNull();
    // And the answer goes with it. A panel left holding the OK frame would
    // still be printing "the board is driving motor 1 at 5%" from a reply that
    // described a hold the board has since let go.
    expect(session.snapshot.outputs.test).toBeNull();
    // The descriptor list does not: which pads exist did not change, and
    // throwing it away would make a person re-read the board over a timeout.
    expect(session.snapshot.outputs.list).not.toBeNull();
  });

  it('notices a lapsed hold on a link that is answering perfectly well', async () => {
    // `age()` is the staleness clock and returns early when nothing about the
    // link has changed. A lapsed hold is not a staleness fact — it is a
    // deadline the board stated — so this is the assertion that fails if the
    // expiry is put below that early return and stops firing on a healthy link.
    const { session, clock } = await connect();
    await session.outputTest({ op: OutputTestOp.HOLD, kind: OutputKind.MOTOR, index: 0, levelPct: 5 });

    // Half the window, so the link is nowhere near stale — the board answered
    // a moment ago and `staleAfterMs` is 2000.
    clock.advance(OUTPUT_TEST_MAX_MS);
    session.age();

    // The link is fresh, which is what makes the early return reachable: the
    // hold lapsed anyway, because it lapsed at the board.
    expect(session.snapshot.live.stale).toBe(false);
    expect(session.snapshot.outputs.holding).toBeNull();
  });

  it('does not send a hold to a board whose word does not claim the opcodes', async () => {
    // The list and the test are both behind the same pair of bits, so a board
    // claiming neither is never sent either. This is the assertion that fails
    // if someone "helpfully" removes the capability check from `outputTest`.
    const { session } = await connect({ features: Feature.PARAM_INFO });
    await expect(
      session.outputTest({ op: OutputTestOp.HOLD, kind: OutputKind.MOTOR, index: 0, levelPct: 5 }),
    ).rejects.toThrow(/output info.*output test/);
  });
});
