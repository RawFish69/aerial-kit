import { render, screen } from '@testing-library/react';
import { describe, expect, it } from 'vitest';

import { armBlockReasons } from '../src/protocol/constants';
import { Feature } from '../src/protocol/features';
import { buildFrame, FrameDecoder } from '../src/protocol/frame';
import { Command } from '../src/protocol/constants';
import { parseStatus, ProtocolError, type Status } from '../src/protocol/messages';
import type { LiveView } from '../src/session/types';
import { ArmingPanel } from '../src/ui/panels';
import { makeBoard } from './helpers';

/**
 * The arming word: STATUS's appended tail, and the panel that reads it.
 *
 * Three separate claims are being kept apart here, and the tests are grouped by
 * which one they are about:
 *
 *  - **Field offsets.** The tail is eight bytes after the motor bytes with no
 *    type byte and no terminator; a reader that started one field late would
 *    still produce four numbers, all plausible, and all wrong. The hand-built
 *    bodies below are what makes a wrong offset a failure rather than a
 *    different-but-rendering answer.
 *  - **Absence.** A 22-byte body is a firmware that predates the tail, and the
 *    panel must say it cannot tell rather than "nothing is in the way". A
 *    partial tail is a truncated frame and throws, like every other short read.
 *  - **The bit to sentence mapping.** The bits are `ak_arm_block_t` values, so
 *    a bit with no name is carried through rather than dropped, and bit 4 —
 *    `AK_ARM_NOT_REQUESTED`, never a bit on the wire — is named as what it is.
 */

// ---- hand-built status bodies ---------------------------------------------

/** A 22-byte status body, exactly the shape before the tail existed. */
function oldStatus(): Uint8Array {
  const bytes = new Uint8Array(22);
  bytes[1] = 1;
  return bytes;
}

/** The same body with the eight-byte arming word appended. */
function withArmingWord(
  flags: number,
  requested: number,
  throttlePct: number,
  tiltDeg: number,
): Uint8Array {
  const bytes = new Uint8Array(30);
  bytes.set(oldStatus());
  const view = new DataView(bytes.buffer);
  view.setUint32(22, flags, true);
  bytes[26] = requested;
  bytes[27] = throttlePct;
  view.setInt16(28, tiltDeg, true);
  return bytes;
}

const THROTTLE_BIT = 1 << 5;
const LEVEL_BIT = 1 << 7;
const SWITCH_HELD_BIT = 1 << 9;

describe('the arming word as the firmware writes it', () => {
  it('reads the four fields at the offsets ak_proto.c appends them', () => {
    const status = parseStatus(
      withArmingWord(SWITCH_HELD_BIT | THROTTLE_BIT | LEVEL_BIT, 1, 34, 41),
    );
    expect(status.arming).not.toBeNull();
    expect(status.arming!.flags).toBe(SWITCH_HELD_BIT | THROTTLE_BIT | LEVEL_BIT);
    expect(status.arming!.requested).toBe(true);
    expect(status.arming!.throttlePct).toBe(34);
    expect(status.arming!.tiltDeg).toBe(41);
  });

  it('reads the tilt as signed, because i16 is what the wire carries', () => {
    // Tilt is unsigned in practice, but the field is `i16` in `ak_proto.h` and
    // a parser that read it unsigned would turn a future negative into 65000.
    expect(parseStatus(withArmingWord(0, 0, 0, -12)).arming!.tiltDeg).toBe(-12);
  });

  it('reads a 22-byte body as an absent word rather than zero flags', () => {
    // This is the whole "absent is not zero" rule: `null` says this firmware
    // predates the field, and `0` would say it reports nothing in the way.
    expect(parseStatus(oldStatus()).arming).toBeNull();
  });

  it('refuses a partial tail instead of reading the fields it can', () => {
    for (const tail of [1, 4, 7]) {
      const short = new Uint8Array(22 + tail);
      short.set(oldStatus());
      expect(() => parseStatus(short)).toThrow(ProtocolError);
    }
  });

  it('refuses a request byte that is neither 0 nor 1', () => {
    expect(() => parseStatus(withArmingWord(0, 2, 0, 0))).toThrow(ProtocolError);
  });

  it('ignores fields a later firmware appends after the word', () => {
    // Trailing fields are appended, never inserted, so a longer body is a newer
    // board rather than a corrupt one. The word is read; the rest is not.
    const longer = new Uint8Array(34);
    longer.set(withArmingWord(THROTTLE_BIT, 1, 50, 0));
    expect(parseStatus(longer).arming!.flags).toBe(THROTTLE_BIT);
  });
});

describe('the bits by name', () => {
  it('names every reason this protocol defines, lowest bit first', () => {
    const reasons = armBlockReasons(
      (1 << 9) | (1 << 1) | (1 << 8) | (1 << 7) | (1 << 6) | (1 << 5) | (1 << 3) | (1 << 2),
    );
    expect(reasons.map((r) => r.bit)).toEqual([1, 2, 3, 5, 6, 7, 8, 9]);
    for (const reason of reasons) expect(reason.text).not.toContain('unnamed');
  });

  it('carries a bit it has no name for instead of dropping it', () => {
    // A firmware that adds reason 11 must not have it silently vanish from a
    // panel whose promise is "every reason at once".
    const reasons = armBlockReasons(1 << 11);
    expect(reasons).toHaveLength(1);
    expect(reasons[0]!.text).toBe('an unnamed reason (bit 11)');
  });

  it('names bit 10, the controller the build cannot fly (roadmap 6.1)', () => {
    const reasons = armBlockReasons(1 << 10);
    expect(reasons).toHaveLength(1);
    expect(reasons[0]!.text).toBe('ctrl_active selects a controller this build cannot fly');
  });

  it('names bit 4 as the thing it is not', () => {
    // AK_ARM_NOT_REQUESTED is 4, and the protocol never sets it as a bit. A
    // board that did is reporting a blocker that is not one.
    const reasons = armBlockReasons(1 << 4);
    expect(reasons).toHaveLength(1);
    expect(reasons[0]!.text).toContain('bit 4');
  });

  it('reports nothing for a clear word', () => {
    expect(armBlockReasons(0)).toEqual([]);
  });
});

// ---- the demo board -------------------------------------------------------

function statusReply(board: ReturnType<typeof makeBoard>): Uint8Array {
  const reply = board.feed(buildFrame(Command.STATUS));
  expect(reply).not.toBeNull();
  const { frames } = new FrameDecoder().push(reply!);
  expect(frames).toHaveLength(1);
  return frames[0]!.payload;
}

describe('the demo board', () => {
  it('appends the word when it claims the capability', () => {
    const board = makeBoard();
    const payload = statusReply(board);
    expect(payload).toHaveLength(30);
    expect(parseStatus(payload).arming).not.toBeNull();
    expect(parseStatus(payload).arming!.flags).toBe(0);
  });

  it('stays 22 bytes when its capability word is absent', () => {
    // The "older firmware" path has to be exercised against a real peer, not a
    // hand-built byte array: `features: null` is the demo board pretending to
    // be a build that predates the tail.
    const board = makeBoard({ features: null });
    const payload = statusReply(board);
    expect(payload).toHaveLength(22);
    expect(parseStatus(payload).arming).toBeNull();
  });

  it('says whether the word was an answer or a switch that is off', () => {
    const board = makeBoard();
    expect(parseStatus(statusReply(board)).arming!.requested).toBe(false);
    board.setArmed(true);
    expect(parseStatus(statusReply(board)).arming!.requested).toBe(true);
  });
});

// ---- the panel ------------------------------------------------------------

function liveWith(arming: Status['arming']): LiveView {
  const status: Status = {
    flightState: 0,
    linkLive: 1,
    gpsFixType: 0,
    gpsSatellites: 0,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 0,
    lat: 0,
    lon: 0,
    motors: [0, 0, 0, 0],
    arming,
  };
  return { status, telemetry: null, armed: 'disarmed', lastSeenMs: 120, stale: false };
}

describe('the Arming panel', () => {
  it('lists every reason, with the numbers that belong to two of them', () => {
    render(
      <ArmingPanel
        live={liveWith({ flags: THROTTLE_BIT | LEVEL_BIT | SWITCH_HELD_BIT, requested: true, throttlePct: 34, tiltDeg: 41 })}
      />,
    );
    expect(screen.getByText(/the throttle is up/)).toHaveTextContent('at 34 per cent');
    expect(screen.getByText(/not level/)).toHaveTextContent('41 degrees from level');
    expect(screen.getByText(/arm switch was already on/)).toBeInTheDocument();
    expect(screen.getByText(/refused an arm request/)).toBeInTheDocument();
  });

  it('says "nothing is in the way" and what that does not cover when the switch is off', () => {
    render(<ArmingPanel live={liveWith({ flags: 0, requested: false, throttlePct: 0, tiltDeg: 0 })} />);
    expect(screen.getByText(/Nothing is in the way/)).toHaveTextContent(
      'not checked yet',
    );
  });

  it('never turns an absent word into a readiness reading', () => {
    render(<ArmingPanel live={liveWith(null)} />);
    expect(screen.getByText(/does not send the arming word/)).toBeInTheDocument();
    expect(screen.queryByText(/Nothing is in the way/)).toBeNull();
  });

  it('says nothing has reported when there is no status at all', () => {
    render(
      <ArmingPanel
        live={{ status: null, telemetry: null, armed: 'unknown', lastSeenMs: null, stale: false }}
      />,
    );
    expect(screen.getByText('Nothing has reported yet.')).toBeInTheDocument();
  });
});
