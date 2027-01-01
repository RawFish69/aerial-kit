import { expect, it } from 'vitest';

import { AerialKitSession } from '../src/session/aerialkit';
import { DemoTransport } from '../src/transport/demo';

const sleep = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));

/** The demo board behind a 40 ms link - a radio, or a slow USB-serial bridge. */
class SlowLink extends DemoTransport {
  override async write(bytes: Uint8Array): Promise<void> {
    await sleep(40);
    return super.write(bytes);
  }
}

it('writes a whole staged table over a slow link without the gate going stale', async () => {
  // The status poll stands aside while writes are in flight, so a long run of
  // writes used to age the armed state past its bound and stop part-way: 25 of
  // 45 values of a restored backup (found by the 2026-10-06 audit).
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const session = new AerialKitSession(new SlowLink() as any, { readHelp: false });
  await session.open();
  await session.refresh();
  const rows = session.snapshot.parameters;
  for (const row of rows) session.edit(row.index, row.boardValue ?? '0');
  const ager = setInterval(() => session.age(), 250);
  const result = await session.writeAll();
  clearInterval(ager);
  expect(result.stopped).toBe(false);
  expect(result.written + result.refused).toBe(rows.length);
  await session.close();
}, 30000);
