import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import {
  Command,
  MISSION_NO_INDEX,
  MISSION_STATUS_TEXT,
  MissionStatus,
  MissionVerb,
  UNKNOWN_COMMAND,
} from '../src/protocol/constants';
import { buildFrame } from '../src/protocol/frame';
import { AerialKitClient } from '../src/protocol/client';
import { parseMission, ProtocolError } from '../src/protocol/messages';
import { waypointSlots } from '../src/protocol/mission';
import { AerialKitSession } from '../src/session/aerialkit';
import { BoardLink, FakeClock, LinkTransport, ManualLink, makeBoard, realParameters, settle } from './helpers';
import type { DemoParameter } from '../src/transport/demo-board';

/**
 * The mission, from the wire up.
 *
 * **One shape for all five verbs, and this file's job is to check that a reader
 * knows which of the seventeen bytes is which.** `status, op, active, requested,
 * count, index, channel, reached, started, cancelled, hold_alt_mm` — the same
 * bytes whatever was asked, because "the state after the verb ran" is the answer
 * to every one of them. There is no walk here, no paging, and nothing to keep
 * consistent between two readings, which is what makes this the shortest
 * protocol file in the app.
 *
 * Three kinds of thing are worth testing, and they are different kinds:
 *
 *  - **Offsets, at the parser.** Eleven fields, four of them multi-byte and one
 *    signed. A reader that got `hold_alt_mm`'s sign wrong would report an
 *    aircraft holding at 4294967 metres; one that read `index` as a plain byte
 *    would draw the first waypoint as the one in progress.
 *  - **The echoed op, at the parser.** `0xFF` means the frame did not say, and
 *    any other out-of-range byte means this firmware has no such verb. Both are
 *    `NO_VERB` and both leave `verb: null`, and a client that could not tell
 *    them apart would send the same bytes again into the same silence.
 *  - **The two facts, at the session.** `requested` and `active` are separate
 *    claims and the demo board can produce the one without the other. A test
 *    that collapsed them would be pinning the exact thing the panel exists to
 *    keep apart.
 */

// ---- hand-built payloads --------------------------------------------------
//
// Hand-built is the point: the parser's job is field offsets, and a payload
// produced by the same code under test would agree with it about a wrong
// offset. This builder mirrors `ak_proto.c`'s `AK_PROTO_CMD_MISSION` reply and
// nothing else.

class Wire {
  private readonly bytes: number[] = [];
  u8(value: number): this {
    this.bytes.push(value & 0xff);
    return this;
  }
  u16(value: number): this {
    // Little-endian, both halves masked: `>>` on a negative would sign-extend
    // the high byte and produce a number the firmware never writes.
    return this.u8(value & 0xff).u8((value >> 8) & 0xff);
  }
  i32(value: number): this {
    return this.u8(value).u8(value >> 8).u8(value >> 16).u8(value >> 24);
  }
  done(): Uint8Array {
    return new Uint8Array(this.bytes);
  }
}

/** The whole reply, in `ak_proto.c`'s order. */
function reply(fields: {
  status: MissionStatus | number;
  op: number;
  active?: boolean;
  requested?: boolean;
  count?: number;
  index?: number;
  channel?: number;
  reached?: number;
  started?: number;
  cancelled?: number;
  holdAltMm?: number;
}): Uint8Array {
  return new Wire()
    .u8(fields.status)
    .u8(fields.op)
    .u8(fields.active ? 1 : 0)
    .u8(fields.requested ? 1 : 0)
    .u8(fields.count ?? 0)
    .u8(fields.index ?? MISSION_NO_INDEX)
    .u8(fields.channel ?? 0)
    .u16(fields.reached ?? 0)
    .u16(fields.started ?? 0)
    .u16(fields.cancelled ?? 0)
    .i32(fields.holdAltMm ?? 0)
    .done();
}

describe('the reply, as a parser sees it', () => {
  it('reads all eleven fields at their own offsets', () => {
    const state = parseMission(
      reply({
        status: MissionStatus.OK,
        op: MissionVerb.STATUS,
        active: true,
        requested: true,
        count: 4,
        index: 2,
        channel: 7,
        reached: 3,
        started: 9,
        cancelled: 1,
        holdAltMm: 120_000,
      }),
    );
    expect(state.status).toBe(MissionStatus.OK);
    expect(state.op).toBe(MissionVerb.STATUS);
    expect(state.verb).toBe(MissionVerb.STATUS);
    expect(state.active).toBe(true);
    expect(state.requested).toBe(true);
    expect(state.count).toBe(4);
    expect(state.index).toBe(2);
    expect(state.channel).toBe(7);
    expect(state.reached).toBe(3);
    expect(state.started).toBe(9);
    expect(state.cancelled).toBe(1);
    expect(state.holdAltMm).toBe(120_000);
  });

  it('reads the altitude as signed, not as a huge unsigned number', () => {
    // Below sea level is a real place and a real reading. Read as a `u32` this
    // would be 4294967.2 metres, which is a panel showing a number the board
    // never sent.
    expect(parseMission(reply({ status: MissionStatus.OK, op: 0, holdAltMm: -1500 })).holdAltMm).toBe(
      -1500,
    );
    // And the two counter bytes little-endian: 0x0102 must read as 258, not 513.
    expect(parseMission(reply({ status: MissionStatus.OK, op: 0, reached: 0x0102 })).reached).toBe(258);
  });

  it('turns the no-index sentinel into null rather than waypoint 255', () => {
    // `NO_INDEX` is deliberately out of range so that "not flying a waypoint"
    // and "flying waypoint zero" cannot be drawn the same way. A reader that
    // passed the byte through would put a 256th slot in the panel.
    const state = parseMission(reply({ status: MissionStatus.OK, op: 0, index: MISSION_NO_INDEX }));
    expect(state.index).toBeNull();
    // And slot zero is a number, not null. This is the pair the sentinel exists
    // to keep apart.
    expect(parseMission(reply({ status: MissionStatus.OK, op: 0, index: 0 })).index).toBe(0);
  });

  it('turns channel zero into null, because zero is "no switch configured"', () => {
    expect(parseMission(reply({ status: MissionStatus.OK, op: 0, channel: 0 })).channel).toBeNull();
    expect(parseMission(reply({ status: MissionStatus.OK, op: 0, channel: 5 })).channel).toBe(5);
  });

  it('leaves `verb` null for an op this protocol does not define', () => {
    // The dispatch echoes the op it was handed rather than correcting it, so a
    // reply carrying 9 is the board saying "you asked for a verb I do not
    // have" — and `verb` is null because there is no name for it.
    const state = parseMission(reply({ status: MissionStatus.NO_VERB, op: 9 }));
    expect(state.status).toBe(MissionStatus.NO_VERB);
    expect(state.op).toBe(9);
    expect(state.verb).toBeNull();
  });

  it('leaves `verb` null for 0xFF, which means the frame did not say', () => {
    // The other `NO_VERB`: a frame too short to carry an op. The two cases are
    // distinguished by the echoed byte and by nothing else, which is why the
    // byte is echoed at all.
    const state = parseMission(reply({ status: MissionStatus.NO_VERB, op: 0xff }));
    expect(state.status).toBe(MissionStatus.NO_VERB);
    expect(state.op).toBe(0xff);
    expect(state.verb).toBeNull();
  });

  it('names the firmware fault when the board answers 0x7F', () => {
    // A command this build does not implement. The parser says *that* rather
    // than turning it into a status number, because the useful sentence is
    // "your firmware predates this", not "status 127".
    const bad = new Wire().u8(UNKNOWN_COMMAND).done();
    expect(() => parseMission(bad)).toThrow(/predates/);
  });

  it('refuses a status this protocol does not define', () => {
    expect(() => parseMission(reply({ status: 5, op: 0 }))).toThrow(ProtocolError);
    expect(() => parseMission(reply({ status: 5, op: 0 }))).toThrow(/not one this protocol defines/);
  });

  it('refuses a frame that is not seventeen bytes', () => {
    // Short: a reply that stopped early must not be read as though the missing
    // bytes were zero.
    const short = new Wire().u8(MissionStatus.OK).u8(MissionVerb.STATUS).done();
    expect(() => parseMission(short)).toThrow(/needed 16 bytes/);
    // Long: trailing bytes mean this parser and the firmware disagree about the
    // frame, and reading the first eleven fields would hide that.
    const long = new Uint8Array([...reply({ status: MissionStatus.OK, op: 0 }), 0]);
    expect(() => parseMission(long)).toThrow(/17 bytes and this one carried 18/);
  });

  it('has a sentence for every status the protocol defines', () => {
    // Walks the enum rather than a list, so a status added to the firmware and
    // forgotten here is a failure rather than a blank Notice.
    for (let status = 0; status <= MissionStatus.NO_FIX; status++) {
      expect(MISSION_STATUS_TEXT[status as MissionStatus]).toBeTruthy();
    }
  });
});

// ---- the client -----------------------------------------------------------

describe('the client sends one byte and takes the state back', () => {
  let link: ManualLink;
  let client: AerialKitClient;

  beforeEach(() => {
    vi.useFakeTimers();
    link = new ManualLink();
    client = new AerialKitClient(link, { timeoutMs: 1000 });
  });

  afterEach(() => {
    client.close();
    vi.useRealTimers();
  });

  it('puts the verb alone in the payload', async () => {
    const promise = client.mission(MissionVerb.START);
    await settle();
    // `sync, sync, version, command, length, args…`: command at 3, length at 4,
    // argument at 5. One byte, and no verb the firmware would have to guess at.
    const sent = link.written[0]!;
    expect(sent[3]).toBe(Command.MISSION);
    expect(sent[4]).toBe(1);
    expect(sent[5]).toBe(MissionVerb.START);
    link.deliver(
      buildFrame(Command.MISSION | 0x80, reply({ status: MissionStatus.OK, op: MissionVerb.START })),
    );
    await expect(promise).resolves.toMatchObject({ status: MissionStatus.OK });
  });

  it('refuses a verb this protocol does not define, without a frame', async () => {
    // `mission` is async, so a refused argument arrives as a rejected promise
    // rather than a synchronous throw. The point of the refusal is that a verb
    // this app has no name for is a verb it has no business putting on a wire
    // whose dispatch would answer `NO_VERB` for it.
    await expect(client.mission(99 as MissionVerb)).rejects.toThrow(RangeError);
    await expect(client.mission(-1 as MissionVerb)).rejects.toThrow(RangeError);
    expect(link.written).toHaveLength(0);
  });
});

// ---- the session ----------------------------------------------------------

interface Built {
  session: AerialKitSession;
  link: BoardLink;
  clock: FakeClock;
}

async function connect(
  options: {
    features?: number | null;
    navigator?: boolean;
    parameters?: readonly DemoParameter[];
  } = {},
): Promise<Built> {
  const clock = new FakeClock();
  const board = makeBoard({
    ...(options.features === undefined ? {} : { features: options.features }),
    ...(options.navigator === undefined ? {} : { navigator: options.navigator }),
    ...(options.parameters === undefined ? {} : { parameters: options.parameters as DemoParameter[] }),
  });
  const link = new BoardLink(board);
  const session = new AerialKitSession(new LinkTransport(link), {
    now: clock.now,
    staleAfterMs: 2000,
    pollMs: 1_000_000,
  });
  await session.open();
  await session.refresh();
  return { session, link, clock };
}

/** A board carrying waypoints, built the way `main.c` registers them. */
function withWaypoints(count: number): DemoParameter[] {
  const rows: DemoParameter[] = [...realParameters()];
  rows.push({ name: 'wp_count', value: String(count), help: 'waypoints in the mission', type: 'u32', group: 6 });
  for (let i = 0; i < count; i++) {
    rows.push({ name: `wp${i}_lat`, value: (51.5 + i / 100).toFixed(7), type: 'float', decimals: 7, min: -90, max: 90, group: 6 });
    rows.push({ name: `wp${i}_lon`, value: (-0.12 - i / 100).toFixed(7), type: 'float', decimals: 7, min: -180, max: 180, group: 6 });
  }
  return rows;
}

beforeEach(() => {
  vi.useFakeTimers();
});

afterEach(() => {
  vi.useRealTimers();
});

describe('the session keeps the board’s whole answer', () => {
  it('starts with nothing read, which is not the same as "no mission"', async () => {
    const { session } = await connect();
    // `state: null` is "this app has not asked". A panel that drew an idle
    // aircraft here would be reporting an answer nobody gave.
    expect(session.snapshot.mission.state).toBeNull();
    expect(session.snapshot.mission.atMs).toBeNull();
    expect(session.snapshot.mission.error).toBeNull();
  });

  it('publishes the state after a verb, and says it is reading while it is', async () => {
    const { session } = await connect({ parameters: withWaypoints(3) });

    const asked = session.mission(MissionVerb.STATUS);
    // Synchronously after the call, before any answer can have arrived.
    expect(session.snapshot.mission.reading).toBe(true);
    await asked;
    expect(session.snapshot.mission.reading).toBe(false);

    const view = session.snapshot.mission;
    expect(view.error).toBeNull();
    expect(view.atMs).not.toBeNull();
    expect(view.state!.count).toBe(3);
    expect(view.state!.status).toBe(MissionStatus.OK);
  });

  it('reports a refusal as the board’s answer, not as an error', async () => {
    // The demo table carries no `wp_count` row, so this board genuinely has
    // nothing to fly — and `START` on it is refused with a status, which is an
    // answer about the aircraft rather than a failed exchange.
    const { session } = await connect();
    await session.mission(MissionVerb.START);

    const view = session.snapshot.mission;
    expect(view.error).toBeNull();
    expect(view.state!.status).toBe(MissionStatus.NO_WAYPOINTS);
    expect(view.state!.verb).toBe(MissionVerb.START);
    // And nothing was left behind: a start with nothing to fly sets no request.
    expect(view.state!.requested).toBe(false);
  });

  it('keeps requested and active apart, which is the whole point of two bytes', async () => {
    const { session } = await connect({ parameters: withWaypoints(2) });
    await session.mission(MissionVerb.START);

    const state = session.snapshot.mission.state!;
    expect(state.status).toBe(MissionStatus.OK);
    // Requested: the board has been asked and has not been told to stop.
    expect(state.requested).toBe(true);
    // Active: nothing is flying. A page has no flight loop, so this board is
    // honestly in the state the two facts exist to describe.
    expect(state.active).toBe(false);
    expect(state.index).toBeNull();
    expect(state.holdAltMm).toBe(0);
    expect(state.started).toBe(1);
  });

  it('takes the request back on stop, and stop works when nothing is running', async () => {
    const { session } = await connect({ parameters: withWaypoints(2) });
    await session.mission(MissionVerb.START);
    expect(session.snapshot.mission.state!.requested).toBe(true);

    await session.mission(MissionVerb.STOP);
    expect(session.snapshot.mission.state!.requested).toBe(false);
    expect(session.snapshot.mission.state!.status).toBe(MissionStatus.OK);

    // Again, from a board that was never asked. Stopping something that is not
    // running is not an error — it is the state the caller asked for.
    await session.mission(MissionVerb.STOP);
    expect(session.snapshot.mission.state!.status).toBe(MissionStatus.OK);
  });

  it('sends stop even while another mission verb is still being answered', async () => {
    // Stop has to be reachable whatever else is happening. A Stop pressed
    // while a slow Start was in flight was dropped by the session's busy
    // guard until 2026-10-06, with no word to the person who pressed it.
    const { session } = await connect({ parameters: withWaypoints(2) });
    const start = session.mission(MissionVerb.START);
    const stop = session.mission(MissionVerb.STOP);
    await Promise.all([start, stop]);
    expect(session.snapshot.mission.state!.requested).toBe(false);
  });

  it('answers home set and home clear with the state, whatever they did', async () => {
    const { session } = await connect();
    await session.mission(MissionVerb.HOME_SET);
    // The demo board reports a 3D fix in `status`, so the same fact decides
    // this and the two cannot disagree.
    expect(session.snapshot.mission.state!.status).toBe(MissionStatus.OK);

    await session.mission(MissionVerb.HOME_CLEAR);
    // Clearing a home that is already clear is not a refusal: there was nothing
    // to forget, and that is the state the caller asked for.
    expect(session.snapshot.mission.state!.status).toBe(MissionStatus.OK);
  });

  it('reports a board with no navigator as NO_NAV, not as an empty mission', async () => {
    // The two produce a count of zero and they are different faults with
    // different fixes. Telling a person the wrong one sends them to write
    // waypoints they cannot fly.
    const { session } = await connect({ navigator: false });
    await session.mission(MissionVerb.STATUS);
    expect(session.snapshot.mission.state!.status).toBe(MissionStatus.NO_NAV);
    expect(session.snapshot.mission.error).toBeNull();
  });

  it('sends nothing at all to a board whose capability word excludes it', async () => {
    const { session, link } = await connect({ features: 0 });
    const feed = link.board.feed.bind(link.board);
    let feeds = 0;
    link.board.feed = (bytes: Uint8Array) => {
      feeds += 1;
      return feed(bytes);
    };

    await session.mission(MissionVerb.START);
    await settle(20);
    // A verb this build cannot parse is a frame that earns `0x7F`, and the
    // panel already says so. Spending the bytes to be told is not a read.
    expect(feeds).toBe(0);
    expect(session.snapshot.mission.state).toBeNull();
    expect(session.snapshot.mission.error).toBeNull();
  });

  it('sends nothing to a board that predates the capability word', async () => {
    const { session, link } = await connect({ features: null });
    const feed = link.board.feed.bind(link.board);
    let feeds = 0;
    link.board.feed = (bytes: Uint8Array) => {
      feeds += 1;
      return feed(bytes);
    };

    await session.mission(MissionVerb.STATUS);
    await settle(20);
    // `null` is "this build does not have the word", which is not a yes.
    expect(feeds).toBe(0);
    expect(session.snapshot.mission.state).toBeNull();
  });

  it('keeps the last reading when the exchange fails, and does not move its age', async () => {
    const { session, link } = await connect({ parameters: withWaypoints(2) });
    await session.mission(MissionVerb.START);
    const atMs = session.snapshot.mission.atMs;
    const before = session.snapshot.mission.state!;
    expect(before.requested).toBe(true);

    // The cable goes when the next request reaches the board. Patching `feed`
    // rather than `write` keeps the write itself real — the frame is built and
    // handed over, and what fails is the answer.
    link.board.feed = () => {
      link.hangUp('the cable was pulled');
      return null;
    };
    await session.mission(MissionVerb.STATUS);
    await settle(20);

    const view = session.snapshot.mission;
    expect(view.error).not.toBeNull();
    // A mission requested before the cable was pulled is still requested, and
    // this app has no way to learn otherwise. Replacing a stale truth with a
    // confident blank is the worse failure.
    expect(view.state).not.toBeNull();
    expect(view.state!.requested).toBe(true);
    // And the age keeps counting from the last real answer, not from the
    // failure.
    expect(view.atMs).toBe(atMs);
  });

  it('is not a poll: nothing is read unless a person asks', async () => {
    const { session } = await connect();
    await session.mission(MissionVerb.STATUS);
    const atMs = session.snapshot.mission.atMs;
    await vi.advanceTimersByTimeAsync(10_000);
    await settle(20);
    expect(session.snapshot.mission.atMs).toBe(atMs);
  });
});

// ---- the waypoint slots ---------------------------------------------------

describe('the waypoint slots come out of the table by name, not by a fixed count', () => {
  it('finds the slots the board has and numbers them from the rows', () => {
    const slots = waypointSlots([
      { name: 'wp1_lat', boardValue: '51.6000000' },
      { name: 'wp0_lat', boardValue: '51.5000000' },
      { name: 'wp1_lon', boardValue: '-0.1300000' },
      { name: 'wp0_lon', boardValue: '-0.1200000' },
      { name: 'wp_count', boardValue: '2' },
    ]);
    expect(slots.map((slot) => slot.index)).toEqual([0, 1]);
    expect(slots[0]!.lat).toBe(51.5);
    expect(slots[1]!.lon).toBeCloseTo(-0.13, 7);
    expect(slots.every((slot) => !slot.incomplete)).toBe(true);
  });

  it('does not assume four: a firmware with six gets six', () => {
    const rows = [];
    for (let i = 0; i < 6; i++) {
      rows.push({ name: `wp${i}_lat`, boardValue: `${50 + i}` });
      rows.push({ name: `wp${i}_lon`, boardValue: `${i}` });
    }
    expect(waypointSlots(rows)).toHaveLength(6);
  });

  it('makes a value it cannot read null, never zero', () => {
    // Zero is a real position in the Gulf of Guinea. A row the board answered
    // with something unreadable must not become a waypoint on the equator.
    const slots = waypointSlots([
      { name: 'wp0_lat', boardValue: '' },
      { name: 'wp0_lon', boardValue: 'not a number' },
    ]);
    expect(slots[0]!.lat).toBeNull();
    expect(slots[0]!.lon).toBeNull();
    // And `null` before the table has been read is not zero either.
    expect(waypointSlots([{ name: 'wp0_lat', boardValue: null }])[0]!.lat).toBeNull();
  });

  it('reports half a waypoint as incomplete rather than as nothing', () => {
    // Dropping it would report a table this app had tidied up instead of the
    // one it read.
    const slots = waypointSlots([{ name: 'wp2_lon', boardValue: '-0.5' }]);
    expect(slots).toHaveLength(1);
    expect(slots[0]!.index).toBe(2);
    expect(slots[0]!.incomplete).toBe(true);
    expect(slots[0]!.lat).toBeNull();
    expect(slots[0]!.lon).toBe(-0.5);
  });

  it('says nothing about a table with no waypoints in it', () => {
    expect(waypointSlots([{ name: 'rate_kp_roll', boardValue: '0.25' }])).toEqual([]);
  });
});

// ---- the demo board, as a peer --------------------------------------------

describe('the demo board, as a peer', () => {
  it('answers all five verbs with the same seventeen bytes', async () => {
    const board = makeBoard();
    const link = new BoardLink(board);
    const client = new AerialKitClient(link, { timeoutMs: 1000 });

    for (const verb of [
      MissionVerb.STATUS,
      MissionVerb.START,
      MissionVerb.STOP,
      MissionVerb.HOME_SET,
      MissionVerb.HOME_CLEAR,
    ]) {
      const state = await client.mission(verb);
      // The op is echoed, so a client can tell which of its own requests it is
      // holding — the replies are otherwise identical in shape.
      expect(state.op).toBe(verb);
    }
    client.close();
  });

  it('refuses a short frame rather than defaulting to verb zero', async () => {
    // The harmful default here is the one that *does* something: an op that
    // named nothing would become verb zero, and the next number along starts a
    // mission. The frame has to be built by hand because the client always
    // writes a byte.
    const board = makeBoard();
    const link = new BoardLink(board);
    let reply_: Uint8Array | null = null;
    link.onData((chunk) => {
      reply_ = chunk;
    });
    link.write(buildFrame(Command.MISSION, new Uint8Array(0)));
    await settle();
    expect(reply_).not.toBeNull();
    // Past the four bytes of sync, version, command and length.
    expect(Array.from(reply_!.subarray(5, 7))).toEqual([MissionStatus.NO_VERB, 0xff]);
  });

  it('refuses a verb this build does not have, echoing the byte it was given', async () => {
    const board = makeBoard();
    const link = new BoardLink(board);
    let reply_: Uint8Array | null = null;
    link.onData((chunk) => {
      reply_ = chunk;
    });
    link.write(buildFrame(Command.MISSION, new Uint8Array([MissionVerb.HOME_CLEAR + 1])));
    await settle();
    // The two refusals are one status byte apart, and the echoed op is the only
    // thing that tells them apart.
    expect(Array.from(reply_!.subarray(5, 7))).toEqual([
      MissionStatus.NO_VERB,
      MissionVerb.HOME_CLEAR + 1,
    ]);
  });

  it('answers 0x7F when the capability word leaves the bit out', async () => {
    const board = makeBoard({ features: 0 });
    const link = new BoardLink(board);
    let reply_: Uint8Array | null = null;
    link.onData((chunk) => {
      reply_ = chunk;
    });
    link.write(buildFrame(Command.MISSION, new Uint8Array([MissionVerb.STATUS])));
    await settle();
    expect(reply_![5]).toBe(UNKNOWN_COMMAND);
  });
});
