import { render, screen, waitFor } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { describe, expect, it, vi } from 'vitest';
import { CHIP_ID, type FlashSegment, type Loader } from '../src/firmware/flash';
import { FlashApp } from '../src/ui/FlashApp';
import { RELEASE } from '../src/firmware/dual-role';
import { FakeDevice, fixture } from './dual-role-fixtures';

function image(size: number, chip: number = CHIP_ID.ESP32_S3): Uint8Array {
  const b = new Uint8Array(size);
  b[0] = 0xe9;
  b[12] = chip;
  return b;
}
function table(): Uint8Array {
  const b = new Uint8Array(96).fill(0xff);
  const v = new DataView(b.buffer);
  [['otadata', 1, 0, 0xe000, 0x2000], ['app0', 0, 0x10, 0x10000, 0x1e0000]].forEach(([n, t, st, o, sz], i) => {
    b.set([0xaa, 0x50, t as number, st as number], i * 32);
    v.setUint32(i * 32 + 4, o as number, true);
    v.setUint32(i * 32 + 8, sz as number, true);
    b.fill(0, i * 32 + 12, i * 32 + 28);
    b.set(new TextEncoder().encode(n as string), i * 32 + 12);
  });
  return b;
}
const file = (name: string, bytes: Uint8Array) => new File([bytes.slice().buffer as ArrayBuffer], name);

describe('the flash firmware page', () => {
  it('checks the files, shows where they go, and flashes only after the note is acknowledged', async () => {
    const user = userEvent.setup();
    const written: FlashSegment[][] = [];
    const loader: Loader = {
      connect: vi.fn(async () => 'ESP32-S3'),
      write: vi.fn(async (s: readonly FlashSegment[], p) => { written.push([...s]); p(0, 1, 1); }),
      finish: vi.fn(async () => {}),
    };
    render(<FlashApp serialAvailable makeLoader={async () => loader} />);
    await user.selectOptions(screen.getByLabelText('Firmware'), 'radio-rx');
    await user.upload(screen.getByLabelText('Image files'), [
      file('bootloader.bin', image(4096)), file('partitions.bin', table()),
      file('boot_app0.bin', new Uint8Array(8192)), file('firmware.bin', image(100000))]);
    const plan = await screen.findByRole('table', { name: 'Flash plan' });
    expect(plan.textContent).toContain('0x10000');
    expect(plan.textContent).toContain('0x0e000');
    const go = screen.getByRole('button', { name: /Flash Radio receiver/ });
    expect(go).toBeDisabled();                                       // the note first
    await user.click(screen.getByLabelText('I have read this and the board is ready'));
    await user.click(go);
    await screen.findByText(/written and verified; the board was reset/);
    expect(written[0]?.map((s) => s.offset)).toEqual([0x0, 0x8000, 0xe000, 0x10000]);
  });

  it('refuses images for the wrong chip without touching the board', async () => {
    const user = userEvent.setup();
    const loader: Loader = { connect: vi.fn(async () => 'ESP32-S3'), write: vi.fn(), finish: vi.fn(async () => {}) };
    render(<FlashApp serialAvailable makeLoader={async () => loader} />);
    await user.selectOptions(screen.getByLabelText('Firmware'), 'radio-diagnostic');
    await user.upload(screen.getByLabelText('Image files'), [
      file('bootloader.bin', image(4096, CHIP_ID.ESP32)), file('partitions.bin', table()), file('firmware.bin', image(1000))]);
    await screen.findByText(/built for ESP32, not ESP32-S3/);
    await user.click(screen.getByLabelText('I have read this and the board is ready'));
    expect(screen.getByRole('button', { name: /Flash Board diagnostic/ })).toBeDisabled();
    await waitFor(() => expect(loader.connect).not.toHaveBeenCalled());
  });
});

describe('the dual-role image', () => {
  const setup = (device = new FakeDevice(), onBusyChange = vi.fn()) => {
    const user = userEvent.setup();
    render(<FlashApp serialAvailable makeLoader={async () => device} onBusyChange={onBusyChange} />);
    return { user, device, onBusyChange };
  };
  const manifestFile = (m: unknown) => new File([JSON.stringify(m)], 'build.json', { type: 'application/json' });
  const go = () => screen.getByRole('button', { name: /Flash the TX and RX image/ });

  it('is the default, shows the release, and explains SW2', () => {
    setup();
    expect(screen.getByLabelText('Firmware')).toHaveValue('radio-dual');
    expect(screen.getByText('AK USB ELRS Rev A3, ExpressLRS 4.1.0')).toBeInTheDocument();
    expect(screen.getByText(RELEASE.manifest.sha256)).toBeInTheDocument();
    expect(screen.getByRole('table', { name: 'Image layout' }).textContent).toContain('0x450000');
    expect(screen.getByText(/The switch is only read at power-up/)).toBeInTheDocument();
  });

  it('refuses a file that is not the released image', async () => {
    const { user, device } = setup();
    await user.upload(screen.getByLabelText('Dual-role image file'), file('x.bin', fixture().bytes));
    expect(await screen.findByRole('alert')).toHaveTextContent('does not match the manifest');
    expect(go()).toBeDisabled();
    expect(device.log).toEqual([]);
  });

  it('flashes one image at 0x0 after the erase warning is accepted', async () => {
    const { user, device, onBusyChange } = setup();
    const f = fixture();
    await user.upload(screen.getByLabelText('Manifest file'), manifestFile(f.manifest));
    await user.upload(screen.getByLabelText('Dual-role image file'), file('x.bin', f.bytes));
    await screen.findByText(/File verified/);
    expect(screen.getByText(/It erases/)).toBeInTheDocument();
    expect(go()).toBeDisabled();
    await user.click(screen.getByRole('checkbox'));
    await user.click(go());
    await screen.findByText(/TX and RX written and verified/);
    expect(device.writes.map((w) => w.map((s) => s.offset))).toEqual([[0]]);
    expect(onBusyChange).toHaveBeenCalledWith(true);
    expect(onBusyChange).toHaveBeenLastCalledWith(false);
  });

  it('gives recovery steps after a failure midway and can try again', async () => {
    const { user, device } = setup();
    const f = fixture();
    device.failAt = 4096;
    await user.upload(screen.getByLabelText('Manifest file'), manifestFile(f.manifest));
    await user.upload(screen.getByLabelText('Dual-role image file'), file('x.bin', f.bytes));
    await screen.findByText(/File verified/);
    await user.click(screen.getByRole('checkbox'));
    await user.click(go());
    const alert = await screen.findByRole('alert');
    expect(alert).toHaveTextContent('Flashing failed partway');
    expect(alert).toHaveTextContent('Hold BOOT (SW1)');
    device.failAt = null;
    await user.click(go());
    await screen.findByText(/TX and RX written and verified/);
  });

  it('will not check a file against a manifest it rejected', async () => {
    const { user } = setup();
    await user.upload(screen.getByLabelText('Dual-role image file'), file('x.bin', fixture().bytes));
    await user.upload(screen.getByLabelText('Manifest file'),
      manifestFile({ ...fixture().manifest, roles: { gpio4_low: 'tx', gpio4_high: 'rx' } }));
    expect(await screen.findByRole('alert')).toHaveTextContent('GPIO4 high for TX');
    expect(screen.queryByRole('button', { name: /Flash the TX and RX image/ })).not.toBeInTheDocument();
  });

  it('explains disabled controls, keeps tables keyboard-scrollable, and handles unreadable image files', async () => {
    const user = userEvent.setup();
    render(<FlashApp serialAvailable={false} />);
    expect(screen.getByRole('region', { name: 'Image layout' })).toHaveAttribute('tabindex', '0');

    const badRead = file('broken.bin', fixture().bytes);
    Object.defineProperty(badRead, 'arrayBuffer', {
      value: () => Promise.reject(new Error('disk removed')),
    });
    await user.upload(screen.getByLabelText('Dual-role image file'), badRead);
    expect(await screen.findByRole('alert')).toHaveTextContent(/Could not read broken\.bin.*disk removed/i);

    const f = fixture();
    await user.upload(screen.getByLabelText('Manifest file'), manifestFile(f.manifest));
    await user.upload(screen.getByLabelText('Dual-role image file'), file('x.bin', f.bytes));
    await screen.findByText(/File verified/);
    expect(screen.getByRole('region', { name: 'Flash plan' })).toHaveAttribute('tabindex', '0');
    expect(screen.getAllByRole('status').some((el) => /no Web Serial/i.test(el.textContent ?? ''))).toBe(true);
    expect(go()).toBeDisabled();
    expect(go()).toHaveAttribute('title', expect.stringMatching(/Web Serial is not available/i));

    // Also confirm unreadable files in the build-files mode show an alert.
    await user.selectOptions(screen.getByLabelText('Firmware'), 'radio-tx');
    const badBuildFile = file('firmware.bin', image(1000));
    Object.defineProperty(badBuildFile, 'arrayBuffer', {
      value: () => Promise.reject(new Error('read aborted')),
    });
    await user.upload(screen.getByLabelText('Image files'), [badBuildFile]);
    expect(await screen.findByRole('alert')).toHaveTextContent(/Could not read the selected image files.*read aborted/i);
  });
});
