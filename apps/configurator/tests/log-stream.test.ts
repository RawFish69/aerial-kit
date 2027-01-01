import { afterEach, expect, it, vi } from 'vitest';

import { crc16 } from '../src/protocol/crc16';
import { AerialKitSession } from '../src/session/aerialkit';

/*
 * The blackbox stream's three edges, found by the 2026-10-06 audit: frames that
 * belong to an earlier stream or to another log, a stream whose DONE never
 * arrives, and a source switched while a read is running.
 */

function frame(command: number, payload: number[]): Uint8Array {
  const body = new Uint8Array([1, command, payload.length, ...payload]);
  const c = crc16(body);
  return new Uint8Array([0xaa, 0x55, ...body, c & 0xff, c >> 8]);
}
const record = (index: number, source = 0) =>
  frame(0x11, [0, source, index & 0xff, index >> 8, ...new Array(91).fill(0)]);
const done = (index: number) => frame(0x11, [2, 0, index & 0xff, index >> 8]);

/** A board that answers what the session asks and pushes what the test says. */
class Board {
  readonly info = { kind: 'demo', label: 'board', detail: 'test' } as const;
  private readonly handlers = new Set<(chunk: Uint8Array) => void>();
  async open(): Promise<void> {}
  async close(): Promise<void> {}
  onData(handler: (chunk: Uint8Array) => void): () => void {
    this.handlers.add(handler);
    return () => this.handlers.delete(handler);
  }
  onClose(): () => void {
    return () => {};
  }
  onError(): () => void {
    return () => {};
  }
  deliver(bytes: Uint8Array): void {
    for (const handler of this.handlers) handler(bytes);
  }
  write(bytes: Uint8Array): void {
    const command = bytes[3]!;
    const args = bytes.subarray(5, 5 + bytes[4]!);
    let payload: number[];
    if (command === 0x09) payload = [0, args[0] ?? 0, 100, 0];
    else if (command === 0x11) {
      const count = args[3]! | (args[4]! << 8);
      const hz = args[5]!;
      payload = count && hz ? [0, args[0]!, 0, 0, args[3]!, args[4]!, hz] : [0, args[0]!, 0, 0, 0, 0, 0];
    } else if (command === 0x05) payload = new Array(22).fill(0);
    else payload = [0x7f];
    queueMicrotask(() => this.deliver(frame(command | 0x80, payload)));
  }
}

function session(board: Board): AerialKitSession {
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  return new AerialKitSession(board as any, { linkAlreadyOpen: true, pollMs: 1e9, readHelp: false });
}

afterEach(() => {
  vi.useRealTimers();
});

it('files each index once, and only this log\'s, however the frames arrive', async () => {
  const board = new Board();
  const s = session(board);
  await s.open();
  await s.selectLog(0);
  await s.streamLog(100);
  for (let i = 0; i < 100; i++) board.deliver(record(i));
  board.deliver(record(5)); // twice
  board.deliver(record(7, 2)); // another log's
  board.deliver(record(150)); // outside the range
  board.deliver(done(100));
  const log = s.snapshot.log;
  const indices = log.records.map((r) => r.index);
  expect(log.records).toHaveLength(100);
  expect(new Set(indices).size).toBe(100);
  expect(log.done).toBe(100);
  await s.close();
});

it('a stream whose DONE is lost ends, and says what is missing, instead of reading for ever', async () => {
  vi.useFakeTimers({ shouldAdvanceTime: true });
  const board = new Board();
  const s = session(board);
  await s.open();
  await s.selectLog(0);
  await s.streamLog(5);
  for (let i = 0; i < 3; i++) board.deliver(record(i));
  await vi.advanceTimersByTimeAsync(3100);
  const log = s.snapshot.log;
  expect(log.reading).toBe(false);
  expect(log.error).toMatch(/went quiet/);
  expect(log.holes).toEqual([3, 4]);
  await s.close();
});

it('switching the source stops the read, and the old log is not filed under the new name', async () => {
  const board = new Board();
  const s = session(board);
  await s.open();
  await s.selectLog(0);
  await s.streamLog(20);
  for (let i = 0; i < 5; i++) board.deliver(record(i));
  await s.selectLog(2);
  expect(s.snapshot.log.reading).toBe(false);
  for (let i = 5; i < 20; i++) board.deliver(record(i));
  board.deliver(done(20));
  expect(s.snapshot.log.source).toBe(2);
  expect(s.snapshot.log.records).toHaveLength(0);
  await s.close();
});
