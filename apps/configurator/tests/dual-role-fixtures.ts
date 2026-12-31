/**
 * A synthetic Rev A3 dual-role image laid out like the released one, with its
 * manifest, and a fake serial device with 8 MB of flash. No firmware bytes.
 */
import { createHash } from 'node:crypto';
import released from '../src/firmware/rev-a3-release.json';
import type { FlashSegment, Loader } from '../src/firmware/flash';

export const sha = (b: Uint8Array) => createHash('sha256').update(b).digest('hex');

function app(size: number, fill: number, chip = 9): Uint8Array {
  const b = new Uint8Array(size).fill(fill);
  b[0] = 0xe9;
  b[12] = chip;
  b[13] = 0;
  return b;
}

export function fixture(chip = 9) {
  const bytes = new Uint8Array(released.image_size).fill(0xff);
  const boot = app(released.bootloader.size, 1, chip);
  const tx = app(released.applications.tx.size, 2, chip);
  const rx = app(released.applications.rx.size, 3, chip);
  bytes.set(boot, 0);
  bytes.set(tx, 0x10000);
  bytes.set(rx, 0x450000);
  const manifest = structuredClone(released);
  manifest.sha256 = sha(bytes);
  manifest.bootloader.sha256 = sha(boot);
  manifest.applications.tx.sha256 = sha(tx);
  manifest.applications.rx.sha256 = sha(rx);
  return { bytes, manifest };
}

export class FakeDevice implements Loader {
  readonly flashData = new Uint8Array(8 * 1024 * 1024).fill(0x55);
  readonly log: string[] = [];
  readonly writes: FlashSegment[][] = [];
  chip = 'ESP32-S3';
  size: number | undefined = 8 * 1024 * 1024;
  /** Fail after this many bytes of a segment have been written. */
  failAt: number | null = null;
  failConnect = false;
  failFinish = false;

  async connect() {
    this.log.push('connect');
    if (this.failConnect) throw new Error('Failed to connect with the device');
    return this.chip;
  }
  async flashBytes() {
    return this.size;
  }
  async write(segments: readonly FlashSegment[], progress: (s: number, w: number, t: number) => void) {
    this.log.push('write');
    this.writes.push([...segments]);
    for (const [i, s] of segments.entries()) {
      const stop = this.failAt ?? s.bytes.length;
      this.flashData.set(s.bytes.subarray(0, stop), s.offset);
      progress(i, stop, s.bytes.length);
      if (this.failAt !== null) throw new Error('serial port lost');
    }
  }
  async finish() {
    this.log.push('finish');
    if (this.failFinish) throw new Error('reset failed');
  }
  async abort() {
    this.log.push('abort');
  }
}
