/** The browser adapter, with esptool-js and Web Serial replaced: what it asks them to do. */
import { createHash } from 'node:crypto';
import { afterEach, describe, expect, it, vi } from 'vitest';

const calls = vi.hoisted(() => ({ write: null as any, disconnect: 0, after: 0 }));

vi.mock('esptool-js', () => ({
  Transport: class {
    async disconnect() {
      calls.disconnect++;
    }
  },
  ESPLoader: class {
    chip = { CHIP_NAME: 'ESP32-S3' };
    async main() {}
    async getFlashSize() {
      return 8192; // esptool-js reports KiB
    }
    async writeFlash(options: unknown) {
      calls.write = options;
    }
    async after() {
      calls.after++;
    }
  },
}));

import { esptoolLoader } from '../src/firmware/esptool';

afterEach(() => vi.unstubAllGlobals());

describe('the esptool-js adapter', () => {
  it('writes unchanged bytes at the given offset, verifies by MD5, and never erases the whole chip', async () => {
    vi.stubGlobal('navigator', { serial: { requestPort: async () => ({}) } });
    const loader = await esptoolLoader();
    expect(await loader.connect()).toBe('ESP32-S3');
    expect(await loader.flashBytes?.()).toBe(8 * 1024 * 1024);
    const bytes = new Uint8Array([0xe9, 0, 0xff, 7]);
    await loader.write([{ role: 'factory', name: 'x.bin', offset: 0, bytes }], () => {});
    expect(calls.write).toMatchObject({ flashSize: 'keep', flashMode: 'keep', flashFreq: 'keep', eraseAll: false });
    expect(calls.write.fileArray).toEqual([{ address: 0, data: String.fromCharCode(...bytes) }]);
    expect(calls.write.calculateMD5Hash(calls.write.fileArray[0].data))
      .toBe(createHash('md5').update(bytes).digest('hex'));

    await loader.abort?.();
    expect([calls.disconnect, calls.after]).toEqual([1, 0]);
  });
});
