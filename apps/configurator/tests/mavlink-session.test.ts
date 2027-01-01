import { describe, expect, it, vi } from 'vitest';

import { detectFirmware } from '../src/protocol/detect';
import { MAVLINK_MESSAGES, MavlinkDecoder } from '../src/protocol/mavlink';
import { MAV_LIMITATIONS, MavBoard } from '../src/session/mavlink';
import dialect from './fixtures/dialect.json';
import { FakeClock, ManualLink } from './helpers';
import { MavFixtureTransport, MavFixtureVehicle, bytes } from './mavlink-link';

/**
 * The MAVLink board: what it reads, and what it cannot do.
 *
 * The vehicle on the other end is the captured one — see `mavlink-link.ts` for
 * why the frames are the reference implementation's rather than this test's.
 * What is under test here is the *session*: that opening the link is passive,
 * that a parameter table is read rather than guessed, and — since milestone 13
 * — that the one write it has is gated, read back and compared rather than
 * assumed. It used to say "the class has no way to express any of the writes
 * MAVLink would allow it", and the tests below that assert what it still cannot
 * do are the part of that sentence that survives.
 */

/** A board opened against a vehicle that has already announced itself, the way
 *  detection leaves things: the heartbeat was heard before the board existed. */
function lastEvent(board: MavBoard) {
  const events = board.snapshot.events;
  return events[events.length - 1];
}

function lastAck(board: MavBoard) {
  const acks = board.snapshot.acks;
  return acks[acks.length - 1];
}

/** The newest parameter write, or undefined. Written as an index rather than
 *  `Array.prototype.at`, which this project's TS target does not carry. */
function lastWrite(board: MavBoard) {
  const writes = board.snapshot.writes;
  return writes[writes.length - 1];
}

/** A frame from a vehicle *newer* than this app's table.
 *
 *  Out of `tools/check-dialect.py`'s newer-peer block, which builds it from
 *  **PX4 1.17.0's own message definition** — so this is the frame a real
 *  autopilot sends, not one this test assembled from the layout it is about to
 *  be checked against. */
function newerPeer(name: string): { readonly frame_hex: string; readonly full_bytes: number } {
  const peer = dialect.newer_peer as unknown as {
    readonly messages: readonly {
      readonly name: string;
      readonly frame_hex: string;
      readonly full_bytes: number;
    }[];
  };
  const entry = peer.messages.find((item) => item.name === name);
  if (entry === undefined) throw new Error(`no newer-peer frame for ${name}`);
  return entry;
}

async function opened(
  transport = new MavFixtureTransport(),
): Promise<{ board: MavBoard; vehicle: MavFixtureVehicle; transport: MavFixtureTransport }> {
  const vehicle = transport.vehicle;
  vehicle.say('HEARTBEAT');
  const board = new MavBoard(transport, { linkAlreadyOpen: true });
  await board.open();
  return { board, vehicle, transport };
}

describe('recognising a MAVLink vehicle from the port alone', () => {
  it('names the vehicle, and says which of it is writable', async () => {
    const vehicle = new MavFixtureVehicle();
    // Announcing on its own schedule, starting after detection has begun. A
    // heartbeat handed over before then would prove nothing: noticing a vehicle
    // that talks unasked is the whole of this step.
    const stop = vehicle.announceEvery(40);
    try {
      const detection = await detectFirmware(vehicle, { probeMs: 20, listenMs: 300 });

      expect(detection.family).toBe('mavlink');
      expect(detection.detail).toContain('ArduPilot');
      expect(detection.detail).toContain('quadrotor');
      expect(detection.detail).toContain('system 1');
      expect(detection.detail).toContain('MAVLink v2');
      // Same correction as the MSP detection string: this said "read-only",
      // and milestone 13 is what made that untrue.
      expect(detection.detail).not.toContain('read-only');
      expect(detection.detail).toContain('parameters readable, and one writable while disarmed');
      expect(detection.mavlink?.heartbeat?.systemId).toBe(1);
      expect(detection.mavlink?.frames).toBeGreaterThan(0);
    } finally {
      stop();
    }
  });

  it('hands the bytes it heard to the board, so nothing waits for a second heartbeat', async () => {
    const vehicle = new MavFixtureVehicle();
    const stop = vehicle.announceEvery(40);
    try {
      const detection = await detectFirmware(vehicle, { probeMs: 20, listenMs: 300 });
      vehicle.say('ATTITUDE');
      await Promise.resolve();
      const heard = [...detection.mavlink!.heard];

      // A fresh transport with nothing on it: the board is built only from the
      // bytes detection kept, so everything it knows it knows from those.
      const board = new MavBoard(new MavFixtureTransport(), {
        linkAlreadyOpen: true,
        replay: heard,
      });
      await board.open();

      expect(board.snapshot.phase).toBe('ready');
      expect(board.snapshot.identity?.systemId).toBe(1);
      // The board's frame count is what a fresh decoder finds in the same
      // bytes — so `replay` decoded them rather than being handed a summary to
      // believe.
      const fresh = new MavlinkDecoder();
      let expected = 0;
      for (const chunk of heard) expected += fresh.push(chunk).frames.length;
      expect(expected).toBeGreaterThan(0);
      expect(board.snapshot.counts.frames).toBe(expected);
    } finally {
      stop();
    }
  });

  it('reports a truncated MAVLink header as a talking link, not as a vehicle', async () => {
    vi.useFakeTimers();
    try {
      const link = new ManualLink();
      // A MAVLink magic and a length and then nothing — the shape of a stray
      // byte in console noise. Three bytes cannot satisfy a checksum that needs
      // a per-message constant, so this is "something is talking", not a PX4.
      setTimeout(() => link.deliver(Uint8Array.of(0xfd, 0x09, 0x00)), 100);
      const pending = detectFirmware(link, { probeMs: 20, listenMs: 60 });
      await vi.advanceTimersByTimeAsync(500);
      const heard = await pending;

      expect(heard.family).toBe('unrecognised');
      expect(heard.firstByte).toBe(0xfd);
      expect(heard.detail).toContain('no MAVLink frame on it passed its checksum');
    } finally {
      vi.useRealTimers();
    }
  });

  it('reports a vehicle that streams without ever announcing itself', async () => {
    vi.useFakeTimers();
    try {
      const vehicle = new MavFixtureVehicle();
      // After both AerialKit hellos and the MSP probe (3 x 20 ms), inside the listen.
      setTimeout(() => vehicle.say('ATTITUDE'), 80);
      const pending = detectFirmware(vehicle, { probeMs: 20, listenMs: 200 });
      await vi.advanceTimersByTimeAsync(600);
      const detection = await pending;

      // Checksum-valid frames arrived, so the link is MAVLink. No heartbeat, so
      // there is no system id and nothing could be addressed — said outright
      // rather than rounded to "recognised".
      expect(detection.family).toBe('mavlink');
      expect(detection.mavlink?.heartbeat).toBeNull();
      expect(detection.detail).toContain('none of them was a heartbeat');
    } finally {
      vi.useRealTimers();
    }
  });
});

describe('a vehicle, listened to', () => {
  it('sends nothing at all until the vehicle has spoken', async () => {
    const transport = new MavFixtureTransport();
    const board = new MavBoard(transport, { linkAlreadyOpen: true });
    // No heartbeat yet, so `open()` is waiting. Nothing has gone out.
    const opening = board.open();
    expect(transport.vehicle.written).toEqual([]);
    expect(board.snapshot.phase).toBe('listening');

    transport.vehicle.say('HEARTBEAT');
    await opening;
    expect(transport.vehicle.written).toEqual([]);
    expect(board.snapshot.counts.sent).toBe(0);
  });

  it('reads the identity and the armed state from the heartbeat', async () => {
    const { board, vehicle } = await opened();
    vehicle.sayArmed(true);
    await Promise.resolve();

    const identity = board.snapshot.identity!;
    expect(identity.autopilotName).toBe('ArduPilot');
    expect(identity.typeName).toBe('quadrotor');
    // The framing that carried it, not the `mavlink_version` field — which is 3
    // on every autopilot alive and says nothing about this connection.
    expect(identity.framing).toBe(2);
    expect(identity.mavlinkVersion).toBe(3);
    expect(board.snapshot.live.armed).toBe('armed');
    expect(board.snapshot.live.stale).toBe(false);
    expect(lastEvent(board)?.text).toContain('ARMED');
  });

  it('keeps the telemetry the vehicle streams unasked', async () => {
    const { board, vehicle } = await opened();
    for (const name of [
      'ATTITUDE', 'GLOBAL_POSITION_INT', 'GPS_RAW_INT', 'SYS_STATUS',
      'VFR_HUD', 'RC_CHANNELS', 'SERVO_OUTPUT_RAW',
    ]) {
      vehicle.say(name);
    }
    await Promise.resolve();

    const live = board.snapshot.live;
    expect(live.attitude?.yawDeg).toBeCloseTo(270.99999501924856, 9);
    expect(live.position?.latDeg).toBeCloseTo(52.1234567, 7);
    expect(live.position?.hdgDeg).toBeCloseTo(271, 6);
    expect(live.sysStatus?.voltageV).toBeCloseTo(12.6, 6);
    // 78% is what the vehicle said. A negative would mean "I do not know", and
    // this board must not turn that into a number.
    expect(live.sysStatus?.batteryRemainingPct).toBe(78);
    expect(live.rc?.chancount).toBe(8);
    expect(live.servos?.servos[0]).toBe(1500);
    expect(board.snapshot.counts.frames).toBeGreaterThanOrEqual(8);
    expect(board.snapshot.counts.issues).toBe(0);
  });

  it('names what the vehicle is streaming', async () => {
    const { board, vehicle } = await opened();
    vehicle.say('ATTITUDE');
    vehicle.say('ATTITUDE');
    await Promise.resolve();

    const seen = board.snapshot.seen;
    expect(seen.find((item) => item.msgid === 30)).toMatchObject({ name: 'ATTITUDE', count: 2 });
    expect(seen.find((item) => item.msgid === 0)?.name).toBe('HEARTBEAT');
    // Nothing was counted as unread: every frame the captured vehicle sends is
    // one this app carries a definition for.
    expect(board.snapshot.counts.unread).toBe(0);
  });

  it('counts a message it cannot verify rather than parsing a guess', async () => {
    const { board, vehicle } = await opened();
    // `V2_EXTENSION` (248) is not in this app's table. Its checksum needs a
    // CRC_EXTRA that is not on the wire, so a real one cannot be told from
    // noise — and this app does not pretend otherwise. The id is overwritten on
    // a copy of a captured frame, which also invalidates that frame's checksum;
    // that is the point. An unknown id is never decoded, so the checksum that
    // would have caught the edit is never consulted.
    vehicle.say('COMMAND_ACK');
    const mangled = Uint8Array.from(vehicle.lastSaid!);
    mangled[7] = 248; // the low byte of the 24-bit message id
    vehicle.sayBytes(mangled);
    await Promise.resolve();

    expect(board.snapshot.counts.unread).toBe(1);
    // Counted as an issue and *not* as a frame: it was never a message. The two
    // frames are the heartbeat and the ack; the mangled copy is neither.
    expect(board.snapshot.counts.issues).toBe(1);
    expect(board.snapshot.counts.frames).toBe(2);
    // And the refusal is on the record, once, rather than as a stream of them.
    expect(lastEvent(board)?.level).toBe('warn');
    expect(lastEvent(board)?.text).toContain('no definition for (id 248)');
  });

  it('reads a newer vehicle’s frame, and says once what it did not read of it', async () => {
    // The frame is PX4 1.17.0's `SYS_STATUS`, built by `tools/check-dialect.py`
    // from PX4's own definition: 31 bytes this app models and three
    // `*_extended` bitmasks it does not. The vehicle is newer than the table,
    // which MAVLink is designed to allow — and the app must both *read* the
    // frame and say plainly that it read only part of it.
    //
    // Before this, `decode()` threw on a payload longer than the message it
    // claimed to be, so every one of these frames was dropped on arrival with a
    // warning, for as long as the link was up.
    const { board, vehicle } = await opened();
    const entry = newerPeer('SYS_STATUS');
    vehicle.sayBytes(bytes(entry.frame_hex));
    await Promise.resolve();
    // Twice, because the interesting half of "reported once" is the second one.
    vehicle.sayBytes(bytes(entry.frame_hex));
    await Promise.resolve();

    // Read, not refused: the fields this app knows arrived.
    expect(board.snapshot.counts.unread).toBe(0);
    expect(board.snapshot.live.sysStatus?.voltageV).toBeCloseTo(0.085);
    expect(board.snapshot.live.sysStatus?.batteryRemainingPct).toBe(93);

    const said = board.snapshot.events.filter((event) => event.text.includes('past this app'));
    expect(said).toHaveLength(1);
    expect(said[0]!.level).toBe('info');
    expect(said[0]!.text).toContain('SYS_STATUS carries 12 bytes');
    // And it does not claim to have shown what it did not.
    expect(said[0]!.text).toContain('will not show what is in the rest');
  });

  it('says nothing about a vehicle that is not ahead of the table', async () => {
    // The other half of a measurement: a frame this app describes in full must
    // produce no line at all, or the message above is noise on every link.
    const { board } = await opened();
    expect(board.snapshot.events.some((event) => event.text.includes('past this app'))).toBe(false);
  });

  it('lets the armed state go stale rather than reading as disarmed', async () => {
    const clock = new FakeClock();
    const transport = new MavFixtureTransport();
    const board = new MavBoard(transport, { linkAlreadyOpen: true, now: clock.now });
    transport.vehicle.sayArmed(true);
    await board.open();
    expect(board.snapshot.live.armed).toBe('armed');

    clock.advance(3000);
    board.age();
    expect(board.snapshot.live.stale).toBe(true);
    expect(board.snapshot.live.armed).toBe('unknown');
  });

  it('follows one vehicle and refuses to average two', async () => {
    const { board, vehicle } = await opened();
    vehicle.say('HEARTBEAT', { base_mode: 0 }, { systemId: 7 });
    await Promise.resolve();

    expect(board.snapshot.identity?.systemId).toBe(1);
    expect(lastEvent(board)?.level).toBe('warn');
    expect(lastEvent(board)?.text).toContain('system 7');
  });
});

describe('reading a parameter table', () => {
  it('asks once, and takes the table the vehicle sends back', async () => {
    const { board, vehicle } = await opened();
    vehicle.parameters = [
      { id: 'RATE_RLL_P', value: 0.5, type: 9 },
      { id: 'FENCE_ENABLE', value: 1, type: 2 },
      { id: 'BATT_CAPACITY', value: 5200, type: 9 },
    ];
    await board.readParameters(2000);

    expect(board.snapshot.parameters.map((p) => p.id)).toEqual([
      'RATE_RLL_P', 'FENCE_ENABLE', 'BATT_CAPACITY',
    ]);
    expect(board.snapshot.parameters[2]?.value).toBe(5200);
    expect(board.snapshot.reading).toBeNull();
  });

  it('addresses the request to the vehicle that spoke', async () => {
    const { board, transport, vehicle } = await opened();
    vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.5, type: 9 }];
    await board.readParameters(2000);

    // One request. The header's system id is this app's own — 255, the
    // conventional ground-station id — and the *target* is the first byte of
    // the payload, which is the id the heartbeat gave. There is no other way to
    // learn it, which is why nothing may be sent before a heartbeat.
    const request = transport.vehicle.written[0]!;
    expect(transport.vehicle.written).toHaveLength(1);
    expect(request[5]).toBe(255);
    expect(request[10]).toBe(1);
  });

  it('says so when the vehicle lists more than it sends', async () => {
    const { board, vehicle } = await opened();
    vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.5, type: 9 }];
    // The captured frame's own answer: forty declared, one sent.
    vehicle.declaredParameterCount = 40;
    await board.readParameters(2000);

    expect(board.snapshot.parameters).toHaveLength(1);
    expect(lastEvent(board)?.text).toBe('the vehicle listed 40 parameters and sent 1');
  });

  it('asks for a stream rate with the command the reference implementation agrees on', async () => {
    const { board, transport } = await opened();
    board.requestStream(30, 4);
    await Promise.resolve();

    expect(transport.vehicle.written).toHaveLength(1);
    expect(board.snapshot.counts.sent).toBe(1);
    // And the ack the vehicle sent back — the captured `COMMAND_ACK`, which is
    // the reference implementation's answer to `MAV_CMD_SET_MESSAGE_INTERVAL`
    // — is kept and named.
    expect(lastAck(board)).toMatchObject({ command: 511, result: 0 });
    expect(lastAck(board)?.resultName).toBe('accepted');
  });

  it('refuses a rate the vehicle could not honour', async () => {
    const { board } = await opened();
    board.requestStream(30, 0);
    expect(board.snapshot.counts.sent).toBe(0);
    expect(lastEvent(board)?.level).toBe('warn');
  });
});

/**
 * A `COMMAND_ACK` is not agreement. It carries a result, and a vehicle that
 * understands `COMMAND_LONG` and refuses the command inside it answers with
 * `MAV_RESULT_UNSUPPORTED` — a well-formed ack that means the opposite of the
 * one the fixture carries.
 *
 * This is the failure mode a configurator is most likely to have, because the
 * ack's *arrival* is the thing that is easy to notice and its *payload* is the
 * thing that has to be read. An app that logs "asked for message 30 at 4 Hz"
 * when it sent the request, and never reconciles the answer, reports success
 * for a telemetry rate the vehicle never agreed to change — and the person
 * watching sees a rate that did not move and an app that says it did.
 */
describe('the answer to a command, which is not always yes', () => {
  it('says the vehicle refused, rather than that the request was made', async () => {
    const { board, vehicle } = await opened();
    vehicle.commandAckResult = 3; // MAV_RESULT_UNSUPPORTED
    board.requestStream(30, 4);
    await Promise.resolve();
    await Promise.resolve();

    expect(lastAck(board)).toMatchObject({ command: 511, result: 3 });
    expect(lastAck(board)?.resultName).toBe('unsupported');
    expect(lastEvent(board)?.level).toBe('warn');
    expect(lastEvent(board)?.text).toContain('refused');
  });

  it('says the vehicle agreed, when it did', async () => {
    const { board } = await opened();
    board.requestStream(30, 4);
    await Promise.resolve();
    await Promise.resolve();

    expect(lastAck(board)?.resultName).toBe('accepted');
    expect(lastEvent(board)?.level).toBe('info');
    expect(lastEvent(board)?.text).toContain('message 30');
  });

  it('does not report agreement for a vehicle that never answered', async () => {
    const { board, vehicle } = await opened();
    // A vehicle that takes the frame and says nothing. Silence is not consent:
    // it is an unanswered request, and the app has to be able to say which of
    // the three it is looking at. `pending` is the honest word for it — the
    // request has not been refused, and it has not been granted.
    vehicle.answersCommandLong = false;
    board.requestStream(30, 4);
    await Promise.resolve();
    await Promise.resolve();

    expect(board.snapshot.acks).toHaveLength(0);
    expect(lastEvent(board)?.text).not.toContain('accepted');
    expect(board.snapshot.streamRequests[0]).toMatchObject({
      msgid: 30, hz: 4, outcome: 'pending', result: null,
    });
  });

  it('marks a superseded request as never answered, not as refused', async () => {
    const { board, vehicle } = await opened();
    vehicle.answersCommandLong = false;
    board.requestStream(30, 4);
    await Promise.resolve();
    board.requestStream(33, 10);
    await Promise.resolve();
    await Promise.resolve();

    // A second request for the same command takes over the answer slot, so the
    // first will never be answered. That is a different fact from a refusal and
    // from a grant, and the row has to say so.
    expect(board.snapshot.streamRequests.map((request) => request.outcome)).toEqual([
      'unanswered',
      'pending',
    ]);
  });

  it('keeps the outcome of each request, not just the last', async () => {
    const { board, vehicle } = await opened();
    board.requestStream(30, 4);
    await Promise.resolve();
    await Promise.resolve();
    vehicle.commandAckResult = 3;
    board.requestStream(33, 10);
    await Promise.resolve();
    await Promise.resolve();

    expect(board.snapshot.streamRequests.map((request) => request.outcome)).toEqual([
      'accepted',
      'unsupported',
    ]);
  });
});

describe('what this board deliberately cannot do', () => {
  it('can write one parameter, and this list is the record of that decision', async () => {
    // **This test used to assert the opposite**, and the day it changed is the
    // day the read-only guarantee was deliberately given up for this family
    // too. It was a list of method names that must not exist, because the type
    // was the safety property — a class with no `writeParameter` cannot write
    // one. That is no longer true, so what replaces it is not a weaker promise
    // but a narrower and more checkable one: the one write that exists is
    // named, and the ones that must never exist are still asserted absent.
    //
    // The MSP half of the same milestone made exactly this trade in
    // `tests/foreign.test.ts`. Both lists are the decision record.
    const { board } = await opened();

    expect(typeof (board as unknown as Record<string, unknown>).writeParameter).toBe('function');

    // The forbidden list is the point. It is what stops the next person adding
    // `arm()` because MAVLink happens to have a command for it.
    for (const forbidden of [
      'arm', 'disarm', 'setMode', 'setParameter', 'save', 'uploadMission',
      'takeoff', 'setHome', 'send', 'command', 'write', 'erase',
    ]) {
      expect(Object.getPrototypeOf(board), forbidden).not.toHaveProperty(forbidden);
    }

    // And the whole surface, listed. This is deliberately exhaustive: adding
    // anything to this class has to be a deliberate act that edits this list in
    // the same commit, so a write cannot arrive quietly.
    const everything = Object.getOwnPropertyNames(Object.getPrototypeOf(board))
      .filter((name) => name !== 'constructor')
      .sort();
    expect(everything).toEqual([
      'age', 'close', 'counts', 'log', 'onCommandAck', 'onFrame', 'onHeartbeat',
      'onIssue', 'onParamValue', 'open', 'patch', 'readParameters',
      'reportBeyondTable', 'requestStream', 'seenList', 'snapshot', 'subscribe',
      'writeParameter',
    ]);
  });

  it('states its limits, starting with the ones that matter', () => {
    const all = MAV_LIMITATIONS.join(' ');
    // The first bullet used to read "Read-only", and this assertion is the
    // place that said so. It now has to say the true thing instead: what this
    // app sends, and that the armed gate is its own rather than the vehicle's.
    expect(MAV_LIMITATIONS[0]).toContain('three messages');
    expect(all).toContain('gated by this app and not by the vehicle');
    expect(all).toContain('erase_all');
    expect(all).toContain('PARAM_SET');
    expect(all).toContain('no way to arm');
    expect(all).toContain('goes stale after 2 s');
    // Every claim about hardware has to be a confession, not a boast.
    expect(all).toContain('has been run against a physical vehicle');

    // The count in that first bullet is derived from the table rather than
    // typed, so it cannot rot the way "twelve" did while the table held
    // fifteen. This asserts the derivation is live rather than that the number
    // happens to be right today.
    expect(all).toContain(`definitions for ${MAVLINK_MESSAGES.length} messages`);
  });
});

/**
 * The one write this family has.
 *
 * Three properties, and each gets a test that fails if it is removed, because
 * together they are the whole of what replaced the read-only type:
 *
 *  1. the gate is checked *before a frame is spent*, and stale is not disarmed;
 *  2. a write is not called agreed until the vehicle's own `PARAM_VALUE` carries
 *     the value that was written — the case a read-only ArduPilot parameter
 *     actually produces, and the one an app that trusted the mere arrival of a
 *     reply would report as a success;
 *  3. there is no separate save, and the command that looks like one is never
 *     sent, because on ArduPilot that command is `AP_Param::erase_all()`.
 */
describe('writing one parameter, and what it takes to call it written', () => {
  /** A board with a parameter already read, which a write requires. */
  async function readable(
    setUp: (vehicle: MavFixtureVehicle) => void = () => {},
    transport = new MavFixtureTransport(),
  ): Promise<{ board: MavBoard; vehicle: MavFixtureVehicle; transport: MavFixtureTransport }> {
    const vehicle = transport.vehicle;
    setUp(vehicle);
    vehicle.say('HEARTBEAT');
    const board = new MavBoard(transport, { linkAlreadyOpen: true });
    await board.open();
    await board.readParameters(2000);
    return { board, vehicle, transport };
  }

  it('sends the frame, and calls it agreed only when the value comes back', async () => {
    const { board } = await readable((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
    });

    await board.writeParameter('RATE_RLL_P', 0.25, 500);

    const write = lastWrite(board);
    expect(write?.id).toBe('RATE_RLL_P');
    expect(write?.outcome).toBe('agreed');
    expect(write?.before).toBe(Math.fround(0.1));
  });

  it('reports a vehicle that kept its own value as disagreed, not as written', async () => {
    // This is the case that matters. `acceptsParamSet = false` is what
    // ArduPilot does for a read-only parameter: it answers with an ordinary
    // `PARAM_VALUE` carrying the old value. Nothing about the frame says
    // "refused", so the *only* way to tell is to compare the number — and an
    // app that reported "a value came back, so it worked" would be wrong here
    // in exactly the direction that matters.
    const { board } = await readable((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
      vehicle.acceptsParamSet = false;
    });

    await board.writeParameter('RATE_RLL_P', 0.25, 500);

    const write = lastWrite(board);
    expect(write?.outcome).toBe('disagreed');
    expect(write?.detail).toContain('the vehicle answered with');
  });

  it('compares at float32 width, because that is what crossed the wire', async () => {
    // `0.1` typed into a JS number and `0.1` read back are different doubles.
    // Comparing them as doubles would report a perfectly successful write as
    // disagreed, so this test fails if the `Math.fround` is dropped.
    const { board } = await readable((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
    });

    await board.writeParameter('RATE_RLL_P', 0.1, 500);

    expect(lastWrite(board)?.outcome).toBe('agreed');
  });

  it('leaves the write unresolved when the vehicle answers nothing', async () => {
    const { board } = await readable((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
      vehicle.answersParamSet = false;
    });

    await board.writeParameter('RATE_RLL_P', 0.25, 30);

    // Not `agreed` — silence is not agreement — and not `disagreed` either,
    // because nothing contradicted it. A third state is the honest answer.
    expect(lastWrite(board)?.outcome).toBe('pending');
  });

  it('refuses while the vehicle is armed, before a frame is spent', async () => {
    const { board, transport } = await readable((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
    });
    transport.vehicle.sayArmed(true);
    await Promise.resolve();
    await Promise.resolve();

    const before = transport.vehicle.written.length;
    await board.writeParameter('RATE_RLL_P', 0.25, 50);

    const write = lastWrite(board);
    expect(write?.outcome).toBe('refused');
    expect(write?.detail).toContain('armed');
    // The gate is only worth anything if it is *before* the write, so this
    // counts frames rather than trusting the sentence above it.
    expect(transport.vehicle.written.length).toBe(before);
  });

  it('refuses when the armed state is stale, because stale is not disarmed', async () => {
    const clock = new FakeClock();
    const transport = new MavFixtureTransport();
    const vehicle = transport.vehicle;
    vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
    vehicle.say('HEARTBEAT');
    const board = new MavBoard(transport, { linkAlreadyOpen: true, now: clock.now });
    await board.open();
    await board.readParameters(2000);

    clock.advance(2500);
    board.age();

    await board.writeParameter('RATE_RLL_P', 0.25, 50);

    const write = lastWrite(board);
    expect(write?.outcome).toBe('refused');
    expect(write?.detail).toContain('stale');
  });

  it('refuses a parameter it has never read, because the write carries its type', async () => {
    const { board } = await readable();

    await board.writeParameter('NEVER_READ', 1, 50);

    const write = lastWrite(board);
    expect(write?.outcome).toBe('refused');
    expect(write?.detail).toContain('read it first');
  });

  it('never sends the command that looks like a save, because it is a wipe', async () => {
    // `MAV_CMD_PREFLIGHT_STORAGE` with `param1 == 2` is
    // `AP_Param::erase_all()` — the pre-flight-storage command that reads like
    // "save to flash" erases every parameter instead. ArduPilot persists a
    // parameter as it is set, so there is nothing to save and nothing this app
    // may send. The `erase` name is also asserted absent from the class in the
    // surface list above; this is the behavioural half of the same fact.
    const { board, transport } = await readable((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.1, type: 9 }];
    });

    await board.writeParameter('RATE_RLL_P', 0.25, 500);

    const sent = transport.vehicle.written.map((frame) => new MavlinkDecoder().push(frame));
    const ids = sent.flatMap((decoded) => decoded.frames.map((frame) => frame.msgid));
    // 76 is `COMMAND_LONG`, the only way this app could ask for a storage
    // operation. It sends none here, and none at any other point on this path.
    expect(ids).not.toContain(76);
    expect(ids).toContain(23);
  });
});
