import { describe, expect, it, vi } from 'vitest';

import { detectFirmware } from '../src/protocol/detect';
import { FOREIGN_LIMITATIONS, MspBoard } from '../src/session/foreign';
import { BoardLink, FakeClock, makeBoard, ManualLink } from './helpers';
import { FixtureLink, FixtureTransport } from './msp-link';

/** A board that answers our own protocol, with everything it was sent kept. */
class RecordingBoardLink extends BoardLink {
  readonly written: Uint8Array[] = [];
  override write(bytes: Uint8Array): void {
    this.written.push(bytes);
    super.write(bytes);
  }
}

describe('telling the firmwares apart', () => {
  it('recognises our own board and asks it nothing else', async () => {
    const link = new RecordingBoardLink(makeBoard());
    const detection = await detectFirmware(link);

    expect(detection.family).toBe('aerialkit');
    expect(detection.detail).toContain('aerialkit-demo');
    // The point of the order. A board that answered our hello is ours, and is
    // never asked an MSP question — on a real board that port carries the
    // console too, and typing at a console is doing.
    expect(link.written.length).toBeGreaterThan(0);
    expect(link.written.every((frame) => frame[0] === 0xaa && frame[1] === 0x55)).toBe(true);
  });

  it('recognises a Betaflight board and says what it will and will not do to it', async () => {
    const detection = await detectFirmware(new FixtureLink('betaflight'));
    expect(detection.family).toBe('msp');
    expect(detection.detail).toContain('BTFL');
    // This assertion used to be `toContain('read-only')`, and it kept passing
    // after the guarantee was given up because the *detection string* had not
    // been updated — a test that agreed with a stale sentence rather than with
    // the app. Both are corrected together, and the word is now asserted
    // absent, because a banner calling a writable board read-only is the exact
    // falsehood milestone 13 was opened to remove.
    expect(detection.detail).not.toContain('read-only');
    expect(detection.detail).toContain('writable while it reports itself disarmed');
  });

  it('recognises INAV as INAV', async () => {
    expect((await detectFirmware(new FixtureLink('inav'))).detail).toContain('INAV');
  });

  it('reports silence as silence', async () => {
    vi.useFakeTimers();
    try {
      const pending = detectFirmware(new ManualLink(), { probeMs: 100, listenMs: 100 });
      await vi.advanceTimersByTimeAsync(1000);
      const detection = await pending;
      expect(detection.family).toBe('silent');
      expect(detection.detail).toContain('nothing answered');
    } finally {
      vi.useRealTimers();
    }
  });

  it('reports a link that is talking in something else as unrecognised, not as a guess', async () => {
    vi.useFakeTimers();
    try {
      const link = new ManualLink();
      // A MAVLink v2 magic and a length, arriving on their own. This app *does*
      // have a MAVLink adapter now, and it still says "I heard something and it
      // was not mine" — because three bytes cannot satisfy a checksum that needs
      // a per-message constant, so no MAVLink frame was actually heard. A stray
      // `0xfd` in console noise must not become a PX4.
      setTimeout(() => link.deliver(Uint8Array.of(0xfd, 0x09, 0x00)), 400);
      const pending = detectFirmware(link, { probeMs: 100, listenMs: 300 });
      await vi.advanceTimersByTimeAsync(1000);
      const detection = await pending;
      expect(detection.family).toBe('unrecognised');
      expect(detection.firstByte).toBe(0xfd);
      expect(detection.detail).toContain('not in a protocol this app implements');
    } finally {
      vi.useRealTimers();
    }
  });
});

describe('a foreign board, read-only', () => {
  it('identifies itself and reads live state', async () => {
    const clock = new FakeClock();
    const transport = new FixtureTransport();
    const board = new MspBoard(transport, { now: clock.now });
    await board.open();

    const snapshot = board.snapshot;
    expect(snapshot.phase).toBe('ready');
    expect(snapshot.identity?.variant.variant).toBe('BTFL');
    expect(snapshot.identity?.board?.boardName).toBe('AERIALKIT-SIM');
    expect(snapshot.identity?.api.apiMinor).toBe(48);
    expect(snapshot.live.armed).toBe('disarmed');
    expect(snapshot.live.stale).toBe(false);
    expect(snapshot.live.attitude).not.toBeNull();
    expect(snapshot.live.gps?.satellites).toBe(11);
  });

  it('can write and save, and this list is the record of that decision', async () => {
    // **This test used to assert the opposite**, and the day it changed is the
    // day the read-only guarantee was deliberately given up. The old assertion
    // was a list of method names that must not exist, because the type was the
    // safety property — a class with no `write` cannot write. That is no longer
    // true, so what replaces it is not a weaker promise but a narrower and more
    // checkable one: the writes that exist are named, and the ones that must
    // never exist are still asserted absent.
    //
    // Keeping the forbidden list is the point. It is what stops the next
    // person adding `arm()` because the protocol happens to have a command.
    const board = new MspBoard(new FixtureTransport());
    await board.open();
    for (const allowed of ['write', 'save']) {
      expect(typeof (board as unknown as Record<string, unknown>)[allowed]).toBe('function');
    }
    // The three the old rule was really about, and the reason it existed.
    for (const forbidden of ['arm', 'disarm', 'setOutput', 'motor', 'command', 'send']) {
      expect(board).not.toHaveProperty(forbidden);
    }
  });

  it('refuses a write while the aircraft is armed, before a frame is spent', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    // The fixture answers the status command with the armed bit set. The board
    // is the authority on whether it is armed, so this is the same reading a
    // real one would give.
    transport.arm();
    await board.poll();

    const before = transport.written.length;
    await board.write('failsafe_throttle', '1200');

    const setting = board.snapshot.settings.find((item) => item.name === 'failsafe_throttle');
    expect(setting?.applied).toBe(false);
    expect(setting?.writeRefusal).toContain('armed');
    // The gate is only worth anything if it is before the write, so this counts
    // frames rather than trusting the sentence above it.
    expect(transport.written.length).toBe(before);
  });

  it('refuses a write when the armed state has gone stale, because stale is not disarmed', async () => {
    const clock = new FakeClock();
    const transport = new FixtureTransport();
    const board = new MspBoard(transport, { now: clock.now });
    await board.open();
    clock.advance(2500);
    board.age();

    const before = transport.written.length;
    await board.write('failsafe_throttle', '1200');
    expect(transport.written.length).toBe(before);
    expect(board.snapshot.settings.find((s) => s.name === 'failsafe_throttle')?.writeRefusal).toContain(
      'stale',
    );
  });

  it('reports a write as applied only when the board echoes the value back', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    // Read first, because "what did it hold before" is a fact about a read
    // that happened and not about a write. A session that invented a `before`
    // it was never told would be reporting its own guess as the board's state.
    await board.lookup('failsafe_throttle');
    await board.write('failsafe_throttle', '1200');

    // Betaflight confirms a set inside the reply to the set, so `applied` here
    // is the board's own echo rather than anything this app believes about the
    // request it sent.
    const setting = board.snapshot.settings.find((item) => item.name === 'failsafe_throttle');
    expect(setting?.applied).toBe(true);
    expect(setting?.value).toBe('1200');
    expect(setting?.before).toBe('1050');

    // And the read-back is a captured one: the stand-in really did hold 1200
    // after that write, so the agreement above is with a fact rather than with
    // the app's own optimism.
    await board.lookup('failsafe_throttle');
    expect(board.snapshot.settings.find((s) => s.name === 'failsafe_throttle')?.value).toBe('1200');
  });

  it('reports a write the board would not take as refused, not as clamped', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    await board.lookup('failsafe_throttle');
    // 9999 is outside the range the board's own description states. **Real
    // Betaflight refuses this; it does not clamp**, and the test that used to
    // live here asserted a clamped 2000 coming back — which was the stand-in's
    // invention rather than either firmware's behaviour. `cliSetSettingByName`
    // returns false for an out-of-range value and the MSP layer turns that into
    // `MSP_RESULT_ERROR`, so what a client gets is a refusal frame and the old
    // value still in place.
    await board.write('failsafe_throttle', '9999');

    const setting = board.snapshot.settings.find((item) => item.name === 'failsafe_throttle');
    expect(setting?.applied).toBe(false);
    expect(setting?.writeRefusal).toContain('refused');
    // The value shown is what the board holds, which is what it held before.
    // Drawing 9999 here, or 2000, would be this app reporting a number the
    // aircraft does not have.
    expect(setting?.value).toBe('1050');
  });

  it("does not take INAV's empty acknowledgement as the board agreeing", async () => {
    const transport = new FixtureTransport('inav');
    const board = new MspBoard(transport);
    await board.open();
    // `describe` before `write`, and on INAV that is not optional: the
    // description is the only place the value's *width* is stated, so a client
    // cannot even build the write until it has read one. Betaflight's text
    // family needs no such step, which is the difference the two encodings make
    // to a client.
    await board.lookup('failsafe_throttle');
    await board.describe('failsafe_throttle');

    // A board that answers the set and keeps its old value. On INAV the reply
    // to a set is empty by design, so this is *exactly* what a client that
    // trusted the ACK would fail to notice — and it is the only way to reach
    // the app's disagreement path now that both stand-ins refuse out-of-range
    // values rather than clamping them.
    transport.link.ignoresWrites = true;
    await board.write('failsafe_throttle', '1200');

    const setting = board.snapshot.settings.find((item) => item.name === 'failsafe_throttle');
    expect(setting?.applied).toBe(false);
    expect(setting?.writeRefusal).toContain('still reads');
  });

  it('does not save on the back of a write, and does save when asked', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();

    await board.write('failsafe_throttle', '1200');
    // A write changes the running configuration. Whether it survives losing the
    // battery is a separate question with a separate answer.
    expect(transport.savedCount()).toBe(0);
    expect(board.snapshot.savedAtMs).toBeNull();

    await board.save();
    expect(transport.savedCount()).toBe(1);
    expect(board.snapshot.savedAtMs).not.toBeNull();
  });

  it('refuses to save while armed, which the board refuses too', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    transport.arm();
    await board.poll();

    await board.save();
    expect(transport.savedCount()).toBe(0);
    const events = board.snapshot.events;
    expect(events[events.length - 1]?.text).toContain('not saving');
  });

  it('reads a setting by name, because the protocol has no way to list them', async () => {
    const board = new MspBoard(new FixtureTransport());
    await board.open();
    await board.lookup('failsafe_throttle');
    await board.describe('failsafe_throttle');

    const setting = board.snapshot.settings.find((item) => item.name === 'failsafe_throttle');
    expect(setting?.value).toBe('1050');
    expect(setting?.refusal).toBeNull();
    expect(setting?.info?.fields['min']).toBe('1000');
    expect(setting?.info?.fields['max']).toBe('2000');
  });

  it('records a refusal as the board saying no, not as an empty value', async () => {
    const board = new MspBoard(new FixtureTransport());
    await board.open();
    await board.lookup('no_such_setting_at_all');

    const setting = board.snapshot.settings.find((item) => item.name === 'no_such_setting_at_all');
    // The two are different facts. A board that has no such setting is not a
    // board whose setting is empty, and a screen that showed "" would be
    // reporting a bug of its own as a property of the aircraft.
    expect(setting?.value).toBeNull();
    expect(setting?.refusal).toContain('does not have a setting by that name');
  });

  it('lets the armed state go stale into unknown, never into disarmed', async () => {
    const clock = new FakeClock();
    const board = new MspBoard(new FixtureTransport(), { now: clock.now });
    await board.open();
    expect(board.snapshot.live.armed).toBe('disarmed');

    clock.advance(2500);
    board.age();
    expect(board.snapshot.live.stale).toBe(true);
    expect(board.snapshot.live.armed).toBe('unknown');
  });

  it('states what it cannot establish', () => {
    // Every claim in here is one this app is making about itself, so the list
    // is asserted rather than left to drift.
    //
    // **'Read-only' is gone from this list, and its absence is the record.**
    // It used to be the first entry, and the day the write half was built the
    // entry stopped being true. What replaced it is narrower and checkable:
    // the sentence below says which act is separate from which, and the INAV
    // clause says what an empty ACK does and does not establish.
    //
    // **'MAVLink is not implemented' is gone too, and for the same reason.**
    // It sat here until 2026-10-02 and this test asserted it, which made the
    // suite agree with a sentence the app had outgrown: `detect.ts` returns
    // `family: 'mavlink'` for a checksum-valid heartbeat and there is a whole
    // MAVLink workspace beside this one. The replacement is the same fact
    // narrowed to what is actually true of *this* page - it speaks MSP - so
    // the assertion below is a reading, not a memory.
    const stated = FOREIGN_LIMITATIONS.join(' ');
    expect(stated).toContain("A write changes the running configuration, not the board's flash");
    expect(stated).toContain('no "list the settings" command');
    expect(stated).toContain('This page speaks MSP');
    expect(stated).toContain('shown on the MAVLink page');
    expect(stated).not.toContain('MAVLink is not implemented');
    expect(stated).toContain('physical board');
    // The two new claims, both about foreign boards rather than about this app:
    expect(stated).toContain('empty acknowledgement');
    expect(stated).toContain('unknown is not disarmed');
  });
});
