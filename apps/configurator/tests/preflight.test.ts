import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import {
  Command,
  MAX_PAYLOAD,
  PREFLIGHT_MAX_LINES,
  PREFLIGHT_NAME_MAX,
  PreflightStatus,
  PreflightVerdict,
} from '../src/protocol/constants';
import { buildFrame } from '../src/protocol/frame';
import { AerialKitClient } from '../src/protocol/client';
import { parsePreflightPage, ProtocolError } from '../src/protocol/messages';
import { AerialKitSession } from '../src/session/aerialkit';
import { BoardLink, FakeClock, LinkTransport, ManualLink, makeBoard, settle } from './helpers';
import type { DemoPreflightLine } from '../src/transport/demo-board';

/**
 * The checklist, from the wire up.
 *
 * **One record, read twice, and this file's job is to check that the two
 * readings are the same record.** The board's console prints the sentences and
 * the wire serves them a page at a time, and the design rule is that `detail` is
 * the console's line *verbatim* — name, reading and all. Rebuilding it from
 * parts would make this app a second author of the firmware's prose, and the two
 * would agree right up until one of them was edited.
 *
 * Three things are worth testing here and they are different kinds of thing:
 *
 *  - **Offsets, at the parser.** A length-prefixed name and a length-prefixed
 *    sentence have no terminators, so a reader that looked for one would read
 *    into the next field and produce a plausible wrong string. Every test below
 *    that builds bytes by hand is checking a field boundary.
 *  - **The walk, at the session.** Index zero first, always, because that is the
 *    request the board rebuilds on; then offsets until `sentenceLength` is
 *    covered. A walk that got this wrong would assemble a sentence out of two
 *    moments of a live board.
 *  - **The three verdicts, and never adding them up.** FAIL, ok and `--` are
 *    three different claims and the panel counts them separately. A test that
 *    collapsed them would be pinning the one thing the firmware spends a byte
 *    keeping apart.
 */

const STALE_AFTER = 2000;

// ---- hand-built payloads --------------------------------------------------
//
// Hand-built is the point: the parser's job is field offsets, and a payload
// produced by the same code under test would agree with it about a wrong
// offset. Each builder mirrors `ak_proto.c`'s `handle_preflight` reply and
// nothing else.

class Wire {
  private readonly bytes: number[] = [];
  u8(value: number): this {
    this.bytes.push(value & 0xff);
    return this;
  }
  u16(value: number): this {
    return this.u8(value).u8(value >> 8);
  }
  ascii(text: string): this {
    for (const character of text) this.u8(character.charCodeAt(0));
    return this;
  }
  done(): Uint8Array {
    return new Uint8Array(this.bytes);
  }
}

/** An `OK` page: `status, index, count, verdict, name_len, name, total, len, detail`. */
function page(
  index: number,
  count: number,
  verdict: PreflightVerdict,
  name: string,
  sentenceLength: number,
  detail: string,
): Uint8Array {
  return new Wire()
    .u8(PreflightStatus.OK)
    .u8(index)
    .u8(count)
    .u8(verdict)
    .u8(name.length)
    .ascii(name)
    .u16(sentenceLength)
    .u8(detail.length)
    .ascii(detail)
    .done();
}

describe('the page, as a parser sees it', () => {
  it('reads every field at its own offset, with no terminator to lean on', () => {
    const reply = parsePreflightPage(
      page(3, 24, PreflightVerdict.PASS, 'outputs', 41, 'dshot 300 kHz, ARR 279, 1204 frames'),
    );
    expect(reply.status).toBe(PreflightStatus.OK);
    expect(reply.index).toBe(3);
    expect(reply.count).toBe(24);
    expect(reply.verdict).toBe(PreflightVerdict.PASS);
    expect(reply.name).toBe('outputs');
    // The sentence's *whole* length, not this page's. It is what tells a reader
    // whether it is holding the whole line or the first slice of one.
    expect(reply.sentenceLength).toBe(41);
    expect(reply.detail).toBe('dshot 300 kHz, ARR 279, 1204 frames');
  });

  it('does not read a name into the sentence that follows it', () => {
    // The name here exactly fills the field with no terminator, so a reader
    // looking for a NUL would run past `total`'s low byte and into the
    // sentence. Fixed-width reading is the only correct one and this is the
    // case that proves it.
    const name = 'x'.repeat(PREFLIGHT_NAME_MAX);
    const reply = parsePreflightPage(page(0, 1, PreflightVerdict.FACT, name, 5, 'hello'));
    expect(reply.name).toBe(name);
    expect(reply.sentenceLength).toBe(5);
    expect(reply.detail).toBe('hello');
  });

  it('refuses a name longer than the protocol field', () => {
    const bytes = new Wire()
      .u8(PreflightStatus.OK)
      .u8(0).u8(1).u8(PreflightVerdict.FACT)
      .u8(PREFLIGHT_NAME_MAX + 1)
      .ascii('n'.repeat(PREFLIGHT_NAME_MAX + 1))
      .u16(0).u8(0)
      .done();
    expect(() => parsePreflightPage(bytes)).toThrow(/longer than the protocol/);
  });

  it('refuses a page carrying more of the sentence than the sentence has', () => {
    // Ten bytes of sentence, `sentenceLength` says five. A reader that trusted
    // the page would append five bytes that belong to nothing — and a walker
    // would overshoot the sentence it is walking.
    const bytes = new Wire()
      .u8(PreflightStatus.OK).u8(0).u8(1).u8(PreflightVerdict.FACT)
      .u8(3).ascii('arm').u16(5).u8(10).ascii('arm: ready').done();
    expect(() => parsePreflightPage(bytes)).toThrow(/carries 10 bytes of a sentence/);
  });

  it('refuses a page with bytes left over after the sentence', () => {
    const bytes = new Wire()
      .u8(PreflightStatus.OK).u8(0).u8(1).u8(PreflightVerdict.FACT)
      .u8(3).ascii('arm').u16(10).u8(10).ascii('arm: ready')
      .u8(0)
      .done();
    expect(() => parsePreflightPage(bytes)).toThrow(/past the sentence it declared/);
  });

  it('refuses a verdict that is not one of the three', () => {
    const bytes = new Wire()
      .u8(PreflightStatus.OK).u8(0).u8(1).u8(7)
      .u8(3).ascii('arm').u16(10).u8(10).ascii('arm: ready').done();
    expect(() => parsePreflightPage(bytes)).toThrow(/not one this protocol defines/);
  });

  it('reads a refusal as exactly three bytes, index and count', () => {
    const reply = parsePreflightPage(new Uint8Array([PreflightStatus.NO_INDEX, 30, 24]));
    expect(reply.status).toBe(PreflightStatus.NO_INDEX);
    expect(reply.index).toBe(30);
    expect(reply.count).toBe(24);
    expect(reply.verdict).toBeNull();
    expect(reply.name).toBeNull();
  });

  it('refuses a refusal with more than the two fields after it', () => {
    expect(() =>
      parsePreflightPage(new Uint8Array([PreflightStatus.NO_INDEX, 30, 24, 0])),
    ).toThrow(/three bytes/);
  });

  it('reads NONE as one byte and nothing else', () => {
    const reply = parsePreflightPage(new Uint8Array([PreflightStatus.NONE]));
    expect(reply.status).toBe(PreflightStatus.NONE);
    expect(reply.index).toBeNull();
    expect(reply.count).toBe(0);
  });

  it('refuses NONE with a body, because a board with no checklist has none to describe', () => {
    expect(() => parsePreflightPage(new Uint8Array([PreflightStatus.NONE, 0]))).toThrow(
      /one byte/,
    );
  });

  it('refuses a status this protocol does not define', () => {
    expect(() => parsePreflightPage(new Uint8Array([9, 0, 1, 0, 3, 97, 114, 109, 0, 0, 0]))).toThrow(
      /not one this protocol defines/,
    );
  });

  it('names 0x7F as a build that predates the opcode, not as an empty checklist', () => {
    // The distinction the whole capability word exists for. A board that
    // answers 0x7F may have a perfectly good checklist; saying "no checklist"
    // about it would send somebody to check their aircraft when the thing to
    // update is their firmware.
    expect(() => parsePreflightPage(new Uint8Array([0x7f]))).toThrow(/predates/);
  });

  it('refuses a reply too short to carry its own status', () => {
    expect(() => parsePreflightPage(new Uint8Array(0))).toThrow(/status/);
  });
});

// ---- the client -----------------------------------------------------------

describe('the client asks for one page at a time', () => {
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

  it('puts the index first and the offset little-endian after it', async () => {
    const promise = client.preflightPage(7, 0x1234);
    await settle();
    // The frame is `sync, sync, version, command, length, args…, crc, crc`:
    // command at 3, length at 4, arguments from 5. The firmware reads `index`
    // then a `u16` little endian, and an offset written the other way round
    // would silently ask for a byte 4608 places along.
    const sent = link.written[0]!;
    expect(sent[3]).toBe(Command.PREFLIGHT);
    expect(sent[4]).toBe(3);
    expect([sent[5], sent[6], sent[7]]).toEqual([7, 0x34, 0x12]);
    link.deliver(buildFrame(Command.PREFLIGHT | 0x80, new Uint8Array([PreflightStatus.NONE])));
    await expect(promise).resolves.toMatchObject({ status: PreflightStatus.NONE });
  });

  it('refuses an index or an offset the wire has no room for', async () => {
    // `preflightPage` is async, so a refused argument arrives as a rejected
    // promise rather than a synchronous throw — and a test that asserted the
    // synchronous form would pass while leaving four unhandled rejections
    // behind it.
    await expect(client.preflightPage(256, 0)).rejects.toThrow(RangeError);
    await expect(client.preflightPage(-1, 0)).rejects.toThrow(RangeError);
    await expect(client.preflightPage(0, 0x10000)).rejects.toThrow(RangeError);
    await expect(client.preflightPage(0, -1)).rejects.toThrow(RangeError);
    // And nothing was put on the wire for any of them: a refused argument must
    // not become a frame the board has to answer.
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
  options: { features?: number | null; preflight?: readonly DemoPreflightLine[] } = {},
): Promise<Built> {
  const clock = new FakeClock();
  const board = makeBoard({
    ...(options.features === undefined ? {} : { features: options.features }),
    ...(options.preflight === undefined ? {} : { preflight: options.preflight }),
  });
  const link = new BoardLink(board);
  const session = new AerialKitSession(new LinkTransport(link), {
    now: clock.now,
    staleAfterMs: STALE_AFTER,
    pollMs: 1_000_000,
  });
  await session.open();
  await session.refresh();
  return { session, link, clock };
}

beforeEach(() => {
  vi.useFakeTimers();
});

afterEach(() => {
  vi.useRealTimers();
});

describe('the session walks it once', () => {
  it('walks index zero first and assembles the board’s whole checklist', async () => {
    const { session } = await connect();
    await session.readPreflight();

    const view = session.snapshot.preflight;
    expect(view.error).toBeNull();
    expect(view.lines).not.toBeNull();
    const lines = view.lines!;
    expect(lines.length).toBeGreaterThan(0);
    expect(lines.length).toBe(view.declared);

    // The order is `preflight_build`'s, and the first and last are the two the
    // firmware puts there on purpose: the console check it opens with and the
    // arming line it sums everything up into.
    expect(lines[0]!.name).toBe('console');
    expect(lines[lines.length - 1]!.name).toBe('arm');

    // Every line carries a name and a sentence, and `detail` is not rebuilt
    // from the name: several of the board's sentences do not repeat it
    // (`outputs` is followed by `dshot 300 kHz, ARR 279, …`). The name is the
    // stable key, the sentence is the console's prose, and a reader that
    // insisted one contained the other would be pinning a coincidence.
    for (const line of lines) {
      expect(line.name).not.toBe('');
      expect(line.detail).not.toBe('');
    }

    // Indexed by their place, because that is what a reader asked for them by.
    lines.forEach((line, at) => expect(line.index).toBe(at));

    // The three verdicts are the firmware's three and no others.
    const verdicts = new Set(lines.map((line) => line.verdict));
    for (const verdict of verdicts) {
      expect([PreflightVerdict.FAIL, PreflightVerdict.PASS, PreflightVerdict.FACT]).toContain(
        verdict,
      );
    }
  });

  it('assembles a sentence too long for one frame, in order and once', async () => {
    // A line whose sentence is more than four frames' worth. Every sentence the
    // demo board builds fits one page, so without this the offset walk in the
    // board and the session would be code no test here ever runs.
    const long = Array.from({ length: 400 }, (_, at) => String(at % 10)).join('');
    const { session } = await connect({
      preflight: [{ name: 'link', verdict: PreflightVerdict.FACT, detail: long }],
    });
    await session.readPreflight();

    const view = session.snapshot.preflight;
    expect(view.error).toBeNull();
    expect(view.lines).toHaveLength(1);
    // Byte-for-byte, not just the right length: a walk that restarted an offset
    // or dropped a page would produce a string of the right size and the wrong
    // contents, and the only way to see that is to compare it.
    expect(view.lines![0]!.detail).toBe(long);
    expect(view.lines![0]!.name).toBe('link');
    // One page cannot have carried it, so more than one round trip happened.
    expect(long.length).toBeGreaterThan(MAX_PAYLOAD);
  });

  it('reads the count the board stated, not the count it assembled', async () => {
    const { session } = await connect();
    await session.readPreflight();
    expect(session.snapshot.preflight.declared).toBe(session.snapshot.preflight.lines!.length);
  });

  it('answers NONE with an empty list rather than a failure', async () => {
    const { session } = await connect({ preflight: [] });
    await session.readPreflight();
    const view = session.snapshot.preflight;
    expect(view.error).toBeNull();
    expect(view.declared).toBe(0);
    expect(view.lines).toEqual([]);
  });

  it('stops at the protocol’s own line bound rather than at whatever came back', async () => {
    // The wire's count field is one byte, so a board can *say* it has more
    // lines than the protocol has ever allowed. The walk is bounded by
    // `AK_PROTO_PREFLIGHT_MAX` rather than by that byte, so a board answering
    // forever cannot hold the read open; the count it stated survives to be
    // reported, which is what the panel's declared-versus-assembled warning is
    // for. Forty lines is past the bound of thirty-two on purpose.
    const many = Array.from({ length: 40 }, (_, at) => ({
      name: `line${at}`,
      verdict: PreflightVerdict.FACT,
      detail: `line${at}: something`,
    }));
    const { session } = await connect({ preflight: many });
    await session.readPreflight();
    const view = session.snapshot.preflight;
    expect(view.error).toBeNull();
    expect(view.declared).toBe(40);
    expect(view.lines!.length).toBe(PREFLIGHT_MAX_LINES);
  });

  it('leaves the view alone on a board whose capability word does not claim it', async () => {
    // The tab is what carries the reason (see `PreflightView`), so the session
    // sends nothing: a walk would be two dozen frames spent earning 0x7F, and
    // the answer is already known from the word.
    const { session } = await connect({ features: null });
    await session.readPreflight();
    expect(session.snapshot.preflight.lines).toBeNull();
    expect(session.snapshot.preflight.atMs).toBeNull();
    expect(session.snapshot.preflight.error).toBeNull();
  });

  it('sends nothing at all for a board with no capability word', async () => {
    const { session, link } = await connect({ features: null });
    // The board side is what is counted, not the client's own tally: `feed` is
    // the only way a frame reaches the board, so if it was never called then
    // nothing went out.
    let feeds = 0;
    const feed = link.board.feed.bind(link.board);
    link.board.feed = (bytes: Uint8Array) => {
      feeds += 1;
      return feed(bytes);
    };
    await session.readPreflight();
    await settle(20);
    expect(feeds).toBe(0);
    expect(session.snapshot.preflight.lines).toBeNull();
  });

  it('keeps what it read when the link dies mid-walk', async () => {
    const long = 'y'.repeat(400);
    const { session, link } = await connect({
      preflight: [
        { name: 'console', verdict: PreflightVerdict.PASS, detail: 'console: fine' },
        { name: 'link', verdict: PreflightVerdict.FACT, detail: long },
      ],
    });
    // The cable goes at a moment the test chooses rather than after a guessed
    // number of microtask turns: the second frame to reach the board is the
    // first page of the long line, so the first line is already assembled and
    // the second is half-read when it dies.
    const feed = link.board.feed.bind(link.board);
    let feeds = 0;
    link.board.feed = (bytes: Uint8Array) => {
      feeds += 1;
      if (feeds === 2) {
        link.hangUp('the cable was pulled');
        return null;
      }
      return feed(bytes);
    };

    await session.readPreflight();
    await settle(20);

    const view = session.snapshot.preflight;
    expect(view.error).not.toBeNull();
    // Half a checklist with the error over it is more use than an empty panel,
    // and the board has already given it.
    expect(view.lines!.length).toBeGreaterThanOrEqual(1);
    expect(view.lines![0]!.name).toBe('console');
  });

  it('is not a poll: reading it again is something a person asks for', async () => {
    const { session } = await connect();
    await session.readPreflight();
    const atMs = session.snapshot.preflight.atMs;
    await vi.advanceTimersByTimeAsync(10_000);
    await settle(20);
    // No interval, no timer, no second read.
    expect(session.snapshot.preflight.atMs).toBe(atMs);
  });

  it('says it is reading while it reads, and stops saying so', async () => {
    const { session } = await connect();
    const walked = session.readPreflight();
    // Synchronously after the call, before any answer can have arrived.
    expect(session.snapshot.preflight.reading).toBe(true);
    await walked;
    expect(session.snapshot.preflight.reading).toBe(false);
  });
});

// ---- the panel's own arithmetic -------------------------------------------

describe('the panel counts the verdicts and never adds them up', () => {
  it('counts FAIL, ok and reading separately, because they are three claims', async () => {
    const { session } = await connect({
      preflight: [
        { name: 'console', verdict: PreflightVerdict.PASS, detail: 'console: fine' },
        { name: 'clock', verdict: PreflightVerdict.FAIL, detail: 'clock: not on its crystal' },
        { name: 'imu', verdict: PreflightVerdict.FACT, detail: 'imu: none fitted' },
        { name: 'baro', verdict: PreflightVerdict.FACT, detail: 'baro: none fitted' },
      ],
    });
    await session.readPreflight();
    const lines = session.snapshot.preflight.lines!;
    expect(lines.filter((line) => line.verdict === PreflightVerdict.FAIL)).toHaveLength(1);
    expect(lines.filter((line) => line.verdict === PreflightVerdict.PASS)).toHaveLength(1);
    expect(lines.filter((line) => line.verdict === PreflightVerdict.FACT)).toHaveLength(2);
    // And the sum is 4, which is not a number the panel is entitled to draw:
    // "4 checks passed" would be a sentence about a board that reported one
    // pass and two readings.
    expect(lines).toHaveLength(4);
  });
});

describe('the demo board, as a peer', () => {
  it('serves the firmware’s line order and rebuilds on index zero', async () => {
    const board = makeBoard();
    const link = new BoardLink(board);
    const client = new AerialKitClient(link, { timeoutMs: 1000 });

    // Index zero, then a later index. The second must come from the same
    // record as the first — the count is the tell.
    const first = await client.preflightPage(0, 0);
    const later = await client.preflightPage(5, 0);
    expect(first.status).toBe(PreflightStatus.OK);
    expect(later.status).toBe(PreflightStatus.OK);
    expect(later.count).toBe(first.count);
    expect(later.index).toBe(5);

    // Off the end is a refusal that still states where the end was.
    const past = await client.preflightPage(first.count, 0);
    expect(past.status).toBe(PreflightStatus.NO_INDEX);
    expect(past.index).toBe(first.count);
    expect(past.count).toBe(first.count);

    client.close();
  });

  it('refuses a short request rather than inventing an index', async () => {
    // `preflightPage` always writes three bytes, so the short form has to be
    // driven from the wire: a frame carrying no arguments at all. The client's
    // own `request` is private and stays private — the point of this test is
    // the board's answer, and a bare frame is what produces one.
    const board = makeBoard();
    const link = new BoardLink(board);
    let reply: Uint8Array | null = null;
    link.onData((chunk) => {
      reply = chunk;
    });
    link.write(buildFrame(Command.PREFLIGHT, new Uint8Array(0)));
    await settle();
    expect(reply).not.toBeNull();
    // Past the four bytes of sync, version, command and length.
    expect(Array.from(reply!.subarray(5, 8))).toEqual([
      PreflightStatus.NO_INDEX,
      0xff,
      0xff,
    ]);
  });
});
