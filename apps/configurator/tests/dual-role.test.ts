import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { describe, expect, it } from 'vitest';
import {
  RELEASE,
  parseManifest,
  planDualRole,
} from '../src/firmware/dual-role';
import { DUAL_ROLE_TARGET, FlashInterrupted, flash } from '../src/firmware/flash';
import released from '../src/firmware/rev-a3-release.json';
import { FakeDevice, fixture, sha } from './dual-role-fixtures';

const planOf = async (f = fixture()) =>
  planDualRole(parseManifest(f.manifest), { name: 'aerialkit-rev-a3-elrs-dual-role.bin', bytes: f.bytes });

describe('the Rev A3 release manifest', () => {
  it('is the file the firmware released, byte for byte', () => {
    const dir = resolve(__dirname, '../../../firmware/elrs-usb-tx-rev-a3/releases', RELEASE.id);
    expect(readFileSync(resolve(__dirname, '../src/firmware/rev-a3-release.json'), 'utf8'))
      .toBe(readFileSync(resolve(dir, 'manifest.json'), 'utf8'));
    expect(RELEASE.manifest.sha256.startsWith(RELEASE.id)).toBe(true);
  });

  it('reads offsets, sizes and hashes', () => {
    const m = parseManifest(released);
    expect(m.imageSize).toBe(8331264);
    expect(m.sha256).toBe('9b48f01f522783d872b72f36c69c7171bcc851e2fcbfe5f60cb717efcb0331b4');
    expect(m.flashSize).toBe(8388608);
    expect(m.partitions.map((p) => [p.name, p.offset])).toEqual(expect.arrayContaining(
      [['tx_0', 0x10000], ['tx_1', 0x2b0000], ['rx_0', 0x450000], ['rx_1', 0x590000], ['role_state', 0x6d0000]]));
    expect(m.applications.tx.offset).toBe(0x10000);
    expect(m.applications.rx.offset).toBe(0x450000);
  });

  it.each([
    ['not JSON', '{', /not JSON/],
    ['another artifact', { ...released, artifact: 'other.bin' }, /artifact/],
    ['a write offset other than 0x0', { ...released, flash_offset: '0x10000' }, /0x0/],
    ['swapped roles', { ...released, roles: { gpio4_low: 'tx', gpio4_high: 'rx' } }, /GPIO4 high/],
    ['an image bigger than the flash', { ...released, image_size: 9_000_000 }, /image_size/],
    ['no hash', { ...released, sha256: 'abc' }, /sha256/],
    ['no partitions', { ...released, partitions: {} }, /tx_0/],
    ['an application past its slot', {
      ...released, applications: { ...released.applications, rx: { ...released.applications.rx, size: 2_000_000 } } }, /rx_0/],
  ])('refuses %s', (_name, input, message) => {
    expect(() => parseManifest(input)).toThrow(message);
  });
});

describe('the dual-role write plan', () => {
  it('is one image at 0x0', async () => {
    const f = fixture();
    const plan = await planOf(f);
    expect(plan.problems).toEqual([]);
    expect(plan.segments.map((s) => [s.offset, s.bytes.length])).toEqual([[0, released.image_size]]);
  });

  it('refuses a file whose hash does not match', async () => {
    const f = fixture();
    f.bytes[0x300000] = 0;
    const plan = await planOf(f);
    expect(plan.problems.join(' ')).toMatch(/SHA-256 .* does not match/);
    expect(plan.segments).toEqual([]);
    const device = new FakeDevice();
    await expect(flash(DUAL_ROLE_TARGET, plan, device)).rejects.toThrow(/not flashing/);
    expect(device.log).toEqual([]);
  });

  it('refuses a file of the wrong size', async () => {
    const f = fixture();
    const plan = await planOf({ ...f, bytes: f.bytes.subarray(0, 1000) });
    expect(plan.problems.join(' ')).toMatch(/1,000 bytes.*8,331,264/);
  });

  it('refuses an image built for another chip', async () => {
    const plan = await planOf(fixture(0));
    expect(plan.problems.join(' ')).toMatch(/built for ESP32, not ESP32-S3/);
  });

  it('refuses a manifest whose application hash disagrees with the image', async () => {
    const f = fixture();
    f.manifest.applications.rx.sha256 = sha(new Uint8Array(1));
    expect((await planOf(f)).problems.join(' ')).toMatch(/RX application/);
  });
});

describe('flashing the dual-role image to a fake device', () => {
  it('writes the file from 0x0 and leaves the last 56 KiB alone', async () => {
    const f = fixture();
    const device = new FakeDevice();
    await flash(DUAL_ROLE_TARGET, await planOf(f), device);
    expect(device.log).toEqual(['connect', 'write', 'finish']);
    expect(sha(device.flashData.subarray(0, f.bytes.length))).toBe(f.manifest.sha256);
    expect(device.flashData.subarray(f.bytes.length).every((b) => b === 0x55)).toBe(true);
  });

  it('refuses the wrong chip before writing', async () => {
    const device = new FakeDevice();
    device.chip = 'ESP32-C3';
    await expect(flash(DUAL_ROLE_TARGET, await planOf(), device)).rejects.toThrow(/ESP32-C3/);
    expect(device.writes).toEqual([]);
  });

  it.each([[4 * 1024 * 1024, /4 MB/], [undefined, /could not be read/]])(
    'refuses a board whose flash is %s bytes', async (size, message) => {
      const device = new FakeDevice();
      device.size = size;
      await expect(flash(DUAL_ROLE_TARGET, await planOf(), device)).rejects.toThrow(message);
      expect(device.writes).toEqual([]);
    });

  it('reports a failure midway as an interrupted write and releases the port without resetting', async () => {
    const device = new FakeDevice();
    device.failAt = 0x200000;
    const error = await flash(DUAL_ROLE_TARGET, await planOf(), device).catch((e: unknown) => e);
    expect(error).toBeInstanceOf(FlashInterrupted);
    expect((error as Error).message).toMatch(/serial port lost/);
    expect(device.log).toEqual(['connect', 'write', 'abort']);

    // The same plan flashes cleanly on a second try.
    device.failAt = null;
    const f = fixture();
    await flash(DUAL_ROLE_TARGET, await planOf(f), device);
    expect(sha(device.flashData.subarray(0, f.bytes.length))).toBe(f.manifest.sha256);
  });

  it('releases the port when it cannot connect, and that is not an interrupted write', async () => {
    const device = new FakeDevice();
    device.failConnect = true;
    const error = await flash(DUAL_ROLE_TARGET, await planOf(), device).catch((e: unknown) => e);
    expect(error).not.toBeInstanceOf(FlashInterrupted);
    expect(device.log).toEqual(['connect', 'abort']);
  });

  it('says the image is written when only the reset fails', async () => {
    const device = new FakeDevice();
    device.failFinish = true;
    await expect(flash(DUAL_ROLE_TARGET, await planOf(), device)).rejects.toThrow(/written.*unplug/i);
    expect(device.log).toEqual(['connect', 'write', 'finish', 'abort']);
  });
});
