import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { LogSource } from '../src/protocol/constants';
import { parseLogInfo } from '../src/protocol/messages';
import { AerialKitClient } from '../src/protocol/client';
import { AerialKitSession } from '../src/session/aerialkit';
import { BoardLink, FakeClock, LinkTransport, makeBoard, settle } from './helpers';
import type { DemoBoard } from '../src/transport/demo-board';

/**
 * The blackbox, from the wire up.
 *
 * This is the first view in the app of something that is *not happening now*,
 * and almost every assertion here is about one of the three ways that changes
 * the honesty rules:
 *
 *  - **`log info` cannot say "no such log".** Its reply is two bytes with no
 *    status, and the firmware writes `count > 0 ? count : 0`, so an absent ring,
 *    an absent reader and an empty ring all arrive as the same zero. Only `log
 *    source` can tell them apart, and a test that read a refusal as zero would
 *    be pinning the app to the wrong one of the three.
 *  - **A refusal is not an error.** `log get` answers a bad index with a status
 *    byte and no body. The board is answering; the answer is "no". A read that
 *    stopped at the first one would abandon a recording over one lost record,
 *    and one that skipped it would splice the neighbours together.
 *  - **The transcript outlives the cable.** A hundred records pulled out of a
 *    log are still true after the port closes. The receiver's bars are cleared
 *    when the link goes, because a frozen bar chart reads as *now* — this must
 *    not be, and the two behaviours sit one file apart.
 */

interface Built {
  session: AerialKitSession;
  board: DemoBoard;
  link: BoardLink;
  clock: FakeClock;
}

async function connect(
  options: {
    logCounts?: readonly (number | null)[];
    /** Whether the link is ever given the chance to push. A stream is frames
     *  the *board* sends, so a test that wants a stream has to let it. */
    push?: boolean;
    /** The firmware's `can_stream`. False is the console's link — one that
     *  accepts the request and then says it will send nothing. */
    canStream?: boolean;
    /** The capability word to report. Omitted is the demo board's own. */
    features?: number;
  } = {},
): Promise<Built> {
  const clock = new FakeClock();
  const board = makeBoard({
    ...(options.logCounts === undefined ? {} : { logCounts: options.logCounts }),
    ...(options.canStream === undefined ? {} : { canStream: options.canStream }),
    ...(options.features === undefined ? {} : { features: options.features }),
  });
  const link = new BoardLink(board, options.push === true);
  const session = new AerialKitSession(new LinkTransport(link), {
    now: clock.now,
    pollMs: 1_000_000,
    rcPollMs: 1_000_000,
    sensorPollMs: 1_000_000,
  });
  await session.open();
  await session.refresh();
  return { session, board, link, clock };
}

let clients: AerialKitClient[] = [];

beforeEach(() => {
  vi.useFakeTimers();
});

afterEach(() => {
  for (const client of clients) client.close();
  clients = [];
  vi.useRealTimers();
});

describe('the reply, field by field', () => {
  it('reads the count from `log info` with no status byte in the way', () => {
    // Two bytes, little-endian, and nothing else. A parser that expected a
    // status byte first would read the low byte of the count as the status and
    // the high byte as the count — which for 256 records is `status 0, count 1`
    // and reads as a perfectly plausible answer.
    expect(parseLogInfo(new Uint8Array([0x00, 0x02]))).toBe(512);
    expect(parseLogInfo(new Uint8Array([0x02, 0x10]))).toBe(4098);
    expect(parseLogInfo(new Uint8Array([0x00, 0x00]))).toBe(0);
  });

  it('gets the board’s own count for each source, from the board', async () => {
    const { session } = await connect({ logCounts: [512, 4096, 2048] });

    const fast = await session.selectLog(LogSource.FAST);
    expect(fast.status).toBe(0);
    expect(fast.source).toBe(LogSource.FAST);
    expect(fast.count).toBe(512);

    const flash = await session.selectLog(LogSource.FLASH);
    expect(flash.count).toBe(2048);
    expect(session.snapshot.log.source).toBe(LogSource.FLASH);
  });

  it('keeps a refusal apart from an empty log', async () => {
    // This board has the fast and long rings and no flash log. The distinction
    // is the whole reason `log source` carries a status byte, and it is the one
    // `log info` cannot make.
    const { session } = await connect({ logCounts: [512, 4096, null] });

    const refused = await session.selectLog(LogSource.FLASH);
    expect(refused.status).not.toBe(0);
    // Null, not zero. Zero would be this app reporting a hardware fact the
    // board did not state.
    expect(refused.count).toBeNull();
    expect(refused.source).toBeNull();
    expect(session.snapshot.log.count).toBeNull();
    expect(session.snapshot.log.error).toMatch(/refused/);
  });
});

describe('selecting a log', () => {
  it('reports the refusal as a value rather than throwing it', async () => {
    const { session } = await connect({ logCounts: [512, null, null] });

    // A board with no long log is not a failure of the exchange. Throwing here
    // would make "this device does not have that ring" indistinguishable from
    // "the board stopped answering", and the panel has a different sentence for
    // each.
    await expect(session.selectLog(LogSource.LONG)).resolves.toMatchObject({ status: 1 });
  });

  it('keeps the transcript when the same log is selected again', async () => {
    const { session } = await connect({ logCounts: [8, null, null] });
    await session.selectLog(LogSource.FAST);
    await session.readLog(8);
    expect(session.snapshot.log.records).toHaveLength(8);

    await session.selectLog(LogSource.FAST);
    // Same log, so the same records: re-asking before a read must not wipe what
    // a person has just read off the board.
    expect(session.snapshot.log.records).toHaveLength(8);
  });

  it('drops them when a different log is selected', async () => {
    const { session } = await connect({ logCounts: [8, 4, null] });
    await session.selectLog(LogSource.FAST);
    await session.readLog(8);

    await session.selectLog(LogSource.LONG);
    // These records are indexed within the fast ring. Leaving them under the
    // long ring's name would draw one ring's recording under another's heading.
    expect(session.snapshot.log.records).toEqual([]);
    expect(session.snapshot.log.count).toBe(4);
  });
});

describe('reading records', () => {
  it('reads them oldest first and stops at the count asked for', async () => {
    const { session } = await connect({ logCounts: [512, null, null] });
    await session.selectLog(LogSource.FAST);
    await session.readLog(5);

    const records = session.snapshot.log.records;
    expect(records.map((record) => record.index)).toEqual([0, 1, 2, 3, 4]);
    expect(session.snapshot.log.done).toBe(5);
    expect(session.snapshot.log.total).toBe(5);
    expect(session.snapshot.log.reading).toBe(false);
  });

  it('never reads past the count the board gave', async () => {
    const { session } = await connect({ logCounts: [3, null, null] });
    await session.selectLog(LogSource.FAST);
    // The caller asks for more than the ring holds. The board's number is the
    // bound, never the caller's — a view with a number field cannot ask off the
    // end of a ring whose size it does not know.
    await session.readLog(1000);

    expect(session.snapshot.log.total).toBe(3);
    expect(session.snapshot.log.records).toHaveLength(3);
  });

  it('refuses to start with no count from the board', async () => {
    const { session } = await connect({ logCounts: [null, null, null] });
    await session.selectLog(LogSource.FAST);
    await session.readLog(10);

    // A read with no denominator is exactly the progress bar this app will not
    // draw, so it does not start at all rather than starting without one.
    expect(session.snapshot.log.reading).toBe(false);
    expect(session.snapshot.log.records).toEqual([]);
    expect(session.snapshot.log.total).toBeNull();
  });

  it('records a refused index as a hole and goes on', async () => {
    const { session, board } = await connect({ logCounts: [6, null, null] });
    // A board that will not give up two records in the middle of the ring — a
    // bad sector, not a broken link. The reply is a status byte and no body, so
    // the records on either side of the refusal are still perfectly good.
    board.setLogRefusals([2, 3]);

    await session.selectLog(LogSource.FAST);
    await session.readLog(6);

    const log = session.snapshot.log;
    expect(log.holes).toEqual([2, 3]);
    // The records either side are kept. A reader that stopped at the first
    // refusal would abandon the whole recording over two lost records.
    expect(log.records.map((record) => record.index)).toEqual([0, 1, 4, 5]);
    expect(log.done).toBe(6);
  });

  it('stops on a link failure and writes one event, not one per record', async () => {
    const { session, link } = await connect({ logCounts: [512, null, null] });
    await session.selectLog(LogSource.FAST);

    const eventsBefore = session.snapshot.events.length;
    const reading = session.readLog(512);
    link.hangUp('the cable was pulled');
    await reading;

    const errors = session.snapshot.events
      .slice(eventsBefore)
      .filter((event) => event.level === 'error');
    // A link failure is not a per-record fact: every later record would fail
    // the same way, and five hundred identical events would bury the one that
    // says what happened.
    expect(errors).toHaveLength(1);
    expect(errors[0]!.text).toMatch(/closed before the board answered/);
    expect(session.snapshot.log.reading).toBe(false);
  });

  it('can be stopped, and keeps the records already back', async () => {
    const { session } = await connect({ logCounts: [512, null, null] });
    await session.selectLog(LogSource.FAST);

    const reading = session.readLog(512);
    session.stopLog();
    await reading;

    const log = session.snapshot.log;
    expect(log.reading).toBe(false);
    expect(log.done).toBeLessThan(512);
    // The point of the button: a person who has seen enough keeps what they
    // have rather than losing the whole read.
    expect(log.records.length).toBe(log.done);
  });

  it('is a no-op when nothing is being read', async () => {
    const { session } = await connect({ logCounts: [8, null, null] });
    await session.selectLog(LogSource.FAST);
    const before = session.snapshot.events.length;
    session.stopLog();
    expect(session.snapshot.events.length).toBe(before);
  });
});

/**
 * Driving a stream to its end.
 *
 * The board has no clock of its own — it is *polled* with one — so a test that
 * wants frames has to hand it the time. `LOG_STREAM_MAX_HZ` is 50, so twenty
 * milliseconds is one interval and every tick here is one frame; the loop runs
 * past the range on purpose, because the last thing a stream sends is a `DONE`
 * frame that arrives at a tick of its own.
 */
async function streamToEnd(built: Built, budget = 64): Promise<void> {
  let at = 1_000_000;
  for (let i = 0; i < budget && built.session.snapshot.log.reading; i++) {
    built.link.tick(at);
    await settle(16);
    at += 20;
  }
}

describe('streaming a range', () => {
  it('fills the transcript from frames the board pushed, and says it did', async () => {
    const built = await connect({ logCounts: [6, null, null], push: true });
    const { session } = built;
    await session.selectLog(LogSource.FAST);

    // Resolves when the *request* is answered, not when the range finishes: the
    // app has no promise to await for the frames, which is exactly the property
    // the mode field exists to record.
    await session.streamLog(6);

    expect(session.snapshot.log.mode).toBe('stream');
    expect(session.snapshot.log.reading).toBe(true);
    expect(session.snapshot.log.total).toBe(6);

    await streamToEnd(built);

    const log = session.snapshot.log;
    expect(log.reading).toBe(false);
    expect(log.records.map((record) => record.index)).toEqual([0, 1, 2, 3, 4, 5]);
    expect(log.done).toBe(6);
    // No error: the range ended because the board said `DONE`, which is the
    // expected end of a stream rather than a failure of one.
    expect(log.error).toBeNull();
  });

  it('decodes a pushed record with the same 66 bytes `log get` returns', async () => {
    // The two paths must not drift: a second decoder for the same layout is how
    // a streamed chart comes to differ from a read one, and the difference would
    // be invisible because both would look like a gyro trace.
    const built = await connect({ logCounts: [6, null, null], push: true });
    const { session } = built;
    await session.selectLog(LogSource.FAST);
    await session.streamLog(6);
    await streamToEnd(built);

    const client = new AerialKitClient(new BoardLink(makeBoard({ logCounts: [6, null, null] })));
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    for (const pushed of session.snapshot.log.records) {
      const asked = await client.logGet(pushed.index);
      expect(pushed).toEqual(asked);
    }
  });

  it('records a hole the board reported and keeps the records either side', async () => {
    const built = await connect({ logCounts: [6, null, null], push: true });
    const { session, board } = built;
    board.setLogRefusals([2, 3]);
    await session.selectLog(LogSource.FAST);

    await session.streamLog(6);
    await streamToEnd(built);

    // A hole in a stream is the board *saying* it has no record there, which is
    // a stronger statement than the missing reply a `get` gap leaves — and the
    // records either side are still perfectly good in both cases.
    const log = session.snapshot.log;
    expect(log.holes).toEqual([2, 3]);
    expect(log.records.map((record) => record.index)).toEqual([0, 1, 4, 5]);
    expect(log.done).toBe(6);
  });

  it('says the link cannot push rather than waiting for frames that are not coming', async () => {
    // The console's answer, and the reason `canStream` exists on the demo board:
    // status 0 with a zero rate. Nothing is wrong — a wire somebody types at is
    // not a place to push frames into — so this is not a refusal and must not be
    // reported as one. What it must not do is leave a progress bar up.
    const { session } = await connect({ logCounts: [6, null, null], canStream: false });

    await session.selectLog(LogSource.FAST);
    await session.streamLog(6);

    const log = session.snapshot.log;
    expect(log.reading).toBe(false);
    expect(log.records).toEqual([]);
    expect(log.error).toMatch(/cannot push frames/);
    // And it is not the refusal's sentence: a device with no such log says
    // "refused", and the two are different facts about different things.
    expect(log.error).not.toMatch(/refused/);
  });

  it('tells the board to stop, so it is not left pushing into a wire nobody reads', async () => {
    const { session, board } = await connect({ logCounts: [512, null, null], push: true });
    await session.selectLog(LogSource.FAST);
    await session.streamLog(512);
    await settle();

    // The control, taken first so that "nothing came back" below is a fact
    // about the stop rather than about a board that was never going to send
    // anything. The board is *asked* what it has due, at an instant one
    // interval into a 50 Hz stream: it has a frame.
    expect(board.poll(1_000_000)).not.toBeNull();

    session.stopLog();
    await settle();
    expect(session.snapshot.log.reading).toBe(false);

    // And now it does not. Nothing in this app is awaiting a promise the stop
    // could break — the frames arrive on their own — so a read a record at a
    // time stops itself between records and a stream has to be *told*. A zero
    // rate is how the protocol says stop, and it is the same request.
    expect(board.poll(1_000_020)).toBeNull();
  });
});

describe('refreshing the count', () => {
  it('re-asks without disturbing the records', async () => {
    const { session, board } = await connect({ logCounts: [8, null, null] });
    await session.selectLog(LogSource.FAST);
    await session.readLog(8);

    // The ring goes on recording while a person reads it.
    board.setLogCount(LogSource.FAST, 9);
    await session.refreshLogCount();

    expect(session.snapshot.log.count).toBe(9);
    expect(session.snapshot.log.records).toHaveLength(8);
    expect(session.snapshot.log.source).toBe(LogSource.FAST);
  });

  it('does nothing when no source is confirmed', async () => {
    const { session } = await connect({ logCounts: [8, null, null] });
    await session.selectLog(LogSource.LONG);
    // The board refused the long ring. `log info`'s answer here would be a
    // zero, and writing it into `count` would replace a null that means "there
    // is no such log" with a zero that means "there is one and it is empty".
    expect(session.snapshot.log.count).toBeNull();

    await session.refreshLogCount();
    expect(session.snapshot.log.count).toBeNull();
  });
});

describe('the link closing', () => {
  it('keeps the transcript and stops claiming to be reading', async () => {
    const { session, link } = await connect({ logCounts: [512, null, null] });
    await session.selectLog(LogSource.FAST);
    await session.readLog(20);
    const held = session.snapshot.log.records.length;
    expect(held).toBe(20);

    // The rc bars are cleared by the same code path, deliberately, and the two
    // sit one file apart: a bar chart is read as *now*, a record is read as
    // *what happened*. Throwing the records away would destroy the only copy
    // the person has of something that already occurred.
    link.hangUp('the cable was pulled');
    await settle();

    expect(session.snapshot.log.records).toHaveLength(held);
    expect(session.snapshot.log.reading).toBe(false);
    // And the receiver's, which are the other kind of reading, are gone.
    expect(session.snapshot.rc.state).toBeNull();
  });
});

describe('the demo board', () => {
  // The board's own numbers, which are the firmware's and not this file's: 384
  // is `AK_LOG_CAPACITY`, the ring the two RAM logs share, and 5 460 is the
  // flash ring's capacity. The *first* of those is the fact the old default
  // hid — this test used to be called "three logs with three different sizes"
  // and asserted 512/4096/2048, none of which is a ring any firmware here has.
  // The two RAM rings hold the same count because they are one ring read at two
  // decimations, which is why the app describes them by duration (about 1.5 s,
  // about 15 s) rather than by size.
  //
  // a flash-capacity check (not in this repository) fails when these three stop agreeing with
  // the firmware's sources; this test is the TypeScript side of the same claim,
  // read through the session rather than off the constants.
  it('has three logs, the two RAM rings the same size because they are one ring at two rates', async () => {
    const { session } = await connect();
    expect((await session.selectLog(LogSource.FAST)).count).toBe(384);
    expect((await session.selectLog(LogSource.LONG)).count).toBe(384);
    expect((await session.selectLog(LogSource.FLASH)).count).toBe(5040);
  });

  it('spaces a record by its own ring, so the timestamps are not a third fiction', async () => {
    const client = new AerialKitClient(new BoardLink(makeBoard()));
    clients.push(client);

    // The same index in three rings is three different instants: 250 Hz out of
    // a 1 kHz loop, every tenth of those, and every fifth of a second. The old
    // board wrote one 20 ms step into all three, which put 384 records of the
    // *fast* ring across 7.7 s in a table under a sentence saying about 1.5 s.
    await client.selectLog(LogSource.FAST);
    expect((await client.logGet(10))!.timeMs).toBe(40);
    await client.selectLog(LogSource.LONG);
    expect((await client.logGet(10))!.timeMs).toBe(400);
    await client.selectLog(LogSource.FLASH);
    expect((await client.logGet(10))!.timeMs).toBe(2000);

    // And the whole ring spans the duration the app states for it: 384 x 4 ms
    // is about 1.5 s, 384 x 40 ms is about 15 s.
    await client.selectLog(LogSource.FAST);
    expect((await client.logGet(383))!.timeMs).toBe(1532);
    await client.selectLog(LogSource.LONG);
    expect((await client.logGet(383))!.timeMs).toBe(15320);
  });

  it('answers a record with the fields the wire layout puts there', async () => {
    const client = new AerialKitClient(new BoardLink(makeBoard()));
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    const first = await client.logGet(0);
    expect(first).not.toBeNull();
    // `ak_log.h`'s 66 bytes, field for field, read back through the demo board's
    // own writer. The first record's phase is 0, so sin is 0 and cos is 1.
    expect(first!.index).toBe(0);
    expect(first!.timeMs).toBe(0);
    expect(first!.gyro).toEqual([0, 90, 0]);
    expect(first!.accel).toEqual([0, 20, 1000]);
    expect(first!.rollDeg).toBe(0);
    expect(first!.pitchDeg).toBe(11);
    // The angles are int16 tenths of a degree and the parser divides by ten.
    // Index 3 is the one that shows it: the board wrote 109, which is 10.9
    // degrees, and a client that forgot the division would report 109 — a
    // number that looks like an angle and is off by a factor of ten.
    const fourth = await client.logGet(3);
    expect(fourth!.pitchDeg).toBeCloseTo(10.9, 5);
    // And the same for the index-0 record above, whose raw 110 is 11.0.
    expect(first!.pitchDeg).toBe(11);
  });

  it('answers an old board with absent filtering columns, not zeroed ones', async () => {
    // A board from before roadmap 2.4 sends 51-byte records, and the three
    // columns that arrived later are then *absent* — null, never 0. The
    // difference is the whole reason the app has a null in the type: a viewer
    // that plotted a zero centre would be showing a measurement nobody took,
    // and 0 Hz is inside the notch's own range so nothing about the number
    // looks wrong.
    //
    // The counts move with it, because they have to: 8 736 is four sectors at
    // 60-byte slots, which is the ring an old board had. The option changes the
    // record's shape alone — see `DemoBoardOptions.logRecordBytes` — so a test
    // that wants the whole old board says so on both options, which is what
    // this does rather than asserting a combination no firmware ever shipped.
    const client = new AerialKitClient(
      new BoardLink(makeBoard({ logRecordBytes: 51, logCounts: [384, 384, 8736] })),
    );
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    const record = await client.logGet(0);
    expect(record).not.toBeNull();
    expect(record!.gyro).toEqual([0, 90, 0]);
    expect(record!.pitchDeg).toBe(11);
    expect(record!.gyroFiltered).toBeNull();
    expect(record!.notchHz).toBeNull();
    expect(record!.notchEngaged).toBeNull();
  });

  it('carries the filtering columns, and they differ from the ones beside them', async () => {
    // The two columns roadmap 2.4 added are only meaningful if a person can see
    // what they mean on the chart, so this board's unfiltered gyro carries a
    // ripple the filtered one does not, and the notch follows it. The
    // assertions below are the relationship rather than a copy of the sine
    // arithmetic: the ripple is measured off the two columns and has to be the
    // same on both axes that carry it, and the notch has to have moved off the
    // firmware's own lower limit.
    const client = new AerialKitClient(new BoardLink(makeBoard()));
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    // Before the motors turn there is nothing to notch out: no ripple, and a
    // centre of zero with nothing engaged — the same reading a real board gives
    // on an axis it has never seen a peak on.
    const grounded = await client.logGet(0);
    expect(grounded!.gyroFiltered).toEqual(grounded!.gyro);
    expect(grounded!.notchHz).toEqual([0, 0, 0]);
    expect(grounded!.notchEngaged).toEqual([0, 0, 0]);

    // From the synthetic arming point on, the raw column is the filtered one
    // plus a ripple, on x and y and not on z.
    const flying = await client.logGet(100);
    expect(flying).not.toBeNull();
    const rippleX = flying!.gyro[0]! - flying!.gyroFiltered![0]!;
    const rippleY = flying!.gyro[1]! - flying!.gyroFiltered![1]!;
    expect(rippleX).not.toBe(0);
    expect(rippleY).toBe(rippleX);
    expect(flying!.gyro[2]).toBe(flying!.gyroFiltered![2]);

    // And the notch is engaged on exactly the two axes that are ringing, with a
    // centre that has left the bottom of its range.
    expect(flying!.notchEngaged).toEqual([1, 1, 0]);
    expect(flying!.notchHz![0]!).toBeGreaterThanOrEqual(200);
    expect(flying!.notchHz![0]!).toBe(flying!.notchHz![1]!);
    expect(flying!.notchHz![2]).toBe(0);

    // It moves as the ring goes on: a centre that never changed would be a
    // column nobody could tell from a stuck one, in a panel whose whole job is
    // showing a centre track a fundamental.
    const later = await client.logGet(200);
    expect(later!.notchHz![0]!).toBeGreaterThan(flying!.notchHz![0]!);
  });

  it('carries the controller columns, and they relate to the ones beside them', async () => {
    // Roadmap 4.1's columns, on the same rule as the filtering ones: the
    // relationship, not the arithmetic. The loop's microsecond clock is the
    // millisecond one times a thousand plus a constant offset, the D term
    // carries the ripple the unfiltered gyro does (and is quiet before the
    // motors turn), and the pack reading is flagged as one.
    const client = new AerialKitClient(new BoardLink(makeBoard()));
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    const grounded = await client.logGet(0);
    const flying = await client.logGet(100);
    expect(flying!.timeUs! - flying!.timeMs * 1000).toBe(grounded!.timeUs! - grounded!.timeMs * 1000);
    expect(grounded!.pidD).toEqual([0, 0, 0]);
    expect(flying!.pidD![0]).not.toBe(0);
    expect(Math.sign(flying!.pidD![0]!)).toBe(Math.sign(flying!.gyro[0]! - flying!.gyroFiltered![0]!));
    expect(flying!.rateSetpoint).not.toBeNull();
    expect(flying!.pidP).not.toBeNull();
    expect(flying!.pidI).not.toBeNull();
    expect(flying!.vbatMv!).toBeGreaterThan(14000);
    expect(flying!.vbatMv!).toBeLessThan(grounded!.vbatMv!);
  });

  it('carries the supervisor and the shadow, the shadow a different trace from the torque', async () => {
    // Roadmap 6.3's columns. The demo's supervisor is idle until the motors
    // turn and supervising after, with no trip; its shadow agrees with the
    // active torque in sign and is softer, so the two traces can be told apart.
    const client = new AerialKitClient(new BoardLink(makeBoard()));
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    const grounded = await client.logGet(0);
    const flying = await client.logGet(100);
    expect(grounded!.supervisorState).toBe(0);
    expect(flying!.supervisorState).toBe(1);
    expect(flying!.supervisorReason).toBe(0);
    expect(flying!.shadowTorque).not.toBeNull();
    expect(flying!.shadowTorque![0]).not.toBe(flying!.torque[0]);
    expect(Math.sign(flying!.shadowTorque![0]!)).toBe(Math.sign(flying!.torque[0]!));
  });

  it('answers a board from before 6.3 with absent supervisor columns, controller ones intact', async () => {
    // 5 460 was the flash ring at 96-byte slots, which is the ring such a board had.
    const client = new AerialKitClient(
      new BoardLink(makeBoard({ logRecordBytes: 87, logCounts: [384, 384, 5460] })),
    );
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    const record = await client.logGet(100);
    expect(record!.vbatMv).not.toBeNull();
    expect(record!.pidD).not.toBeNull();
    expect(record!.supervisorState).toBeNull();
    expect(record!.supervisorReason).toBeNull();
    expect(record!.shadowTorque).toBeNull();
  });

  it('answers a board from before 4.1 with absent controller columns, filtering ones intact', async () => {
    // 6 552 was the flash ring at 80-byte slots, which is the ring such a board had.
    const client = new AerialKitClient(
      new BoardLink(makeBoard({ logRecordBytes: 66, logCounts: [384, 384, 6552] })),
    );
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    const record = await client.logGet(100);
    expect(record!.gyroFiltered).not.toBeNull();
    expect(record!.notchEngaged).toEqual([1, 1, 0]);
    expect(record!.timeUs).toBeNull();
    expect(record!.rateSetpoint).toBeNull();
    expect(record!.pidP).toBeNull();
    expect(record!.pidI).toBeNull();
    expect(record!.pidD).toBeNull();
    expect(record!.vbatMv).toBeNull();
  });

  it('refuses an index past the end rather than inventing a record', async () => {
    const client = new AerialKitClient(new BoardLink(makeBoard({ logCounts: [4, null, null] })));
    clients.push(client);
    await client.selectLog(LogSource.FAST);

    expect(await client.logGet(4)).toBeNull();
    expect(await client.logGet(0)).not.toBeNull();
  });
});
