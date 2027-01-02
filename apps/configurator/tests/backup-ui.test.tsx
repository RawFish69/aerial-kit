import { fireEvent, render, screen } from '@testing-library/react';
import { describe, expect, it, vi } from 'vitest';
import type { ParameterRow, SessionSnapshot } from '../src/session/types';
import { BackupView, MASK } from '../src/ui/views/Backup';

function row(index: number, name: string, boardValue: string | null): ParameterRow {
  return {
    index,
    name,
    boardValue,
    edited: null,
    meta: null,
    metaUnavailable: null,
    write: null,
    changedFromBoot: false,
  };
}

function snapshotOf(rows: ParameterRow[], configHash: number | null = 12345): SessionSnapshot {
  return {
    phase: 'ready',
    identity: {
      product: 'aerialkit-f405',
      protocolVersion: 1,
      parameterCount: rows.length,
      changedSinceSaved: '0',
      features: null,
      configHash,
      isDemo: false,
    },
    parameters: rows,
    unsaved: 0,
    permission: { allowed: true, reason: 'disarmed' },
    limitations: [],
    events: [],
    readError: null,
    readProgress: null,
    openedAtMs: null,
    telemetry: { agreedHz: null, received: 0, lastFrameMs: null },
    live: { status: null, telemetry: null, armed: 'disarmed', lastSeenMs: 20, stale: false },
    rc: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
    sensors: { answers: {}, error: null, atMs: null, watching: false, rounds: 0, failed: 0 },
    outputs: {
      list: null,
      error: null,
      atMs: null,
      listing: false,
      test: null,
      holding: null,
      untilMs: null,
      testError: null,
    },
    transport: { label: 'demo', detail: 'in this page' },
    counts: { frames: 0, telemetry: 0, issues: 0, writes: 0 },
  } as unknown as SessionSnapshot;
}

function actions() {
  return {
    edit: vi.fn(),
    revert: vi.fn(),
    write: vi.fn(),
    reread: vi.fn(),
    writeAll: vi.fn(),
    reset: vi.fn(),
  };
}

function pickFile(file: File) {
  const input = screen.getByLabelText('Backup parameter file') as HTMLInputElement;
  fireEvent.change(input, { target: { files: [file] } });
}

describe('BackupView', () => {
  it('disables export and import before the table is read and explains masked/unread omissions', () => {
    const empty = render(<BackupView snapshot={snapshotOf([])} actions={actions()} busy={false} />);
    expect(screen.getByRole('button', { name: 'Save to file' })).toBeDisabled();
    expect(screen.getByRole('button', { name: 'Choose a file' })).toBeDisabled();
    expect(screen.getByText(/table has not been read yet/i)).toBeInTheDocument();
    empty.unmount();

    render(
      <BackupView
        snapshot={snapshotOf([
          row(0, 'roll_kp', '0.250'),
          row(1, 'wifi_password', MASK),
          row(2, 'pitch_kp', null),
        ])}
        actions={actions()}
        busy={false}
      />,
    );
    expect(screen.getByRole('button', { name: 'Save to file' })).toBeEnabled();
    expect(screen.getByText('1 rows will be written.')).toBeInTheDocument();
    expect(screen.getByText(/1 secret row will be left out/i)).toBeInTheDocument();
    expect(screen.getByText(/1 row\(s\) the board has not sent a value for/i)).toBeInTheDocument();
  });

  it('rejects JSON backup files with an alert instead of silently skipping lines', async () => {
    const acts = actions();
    render(
      <BackupView
        snapshot={snapshotOf([row(0, 'roll_kp', '0.250')])}
        actions={acts}
        busy={false}
      />,
    );

    pickFile(new File(['{"roll_kp": 0.4}'], 'old-backup.json', { type: 'application/json' }));
    const alert = await screen.findByRole('alert');
    expect(alert).toHaveTextContent(/looks like JSON/i);
    expect(alert).toHaveTextContent(/name=value text format/i);
    expect(alert).toHaveTextContent(/Nothing was staged/i);
    expect(acts.edit).not.toHaveBeenCalled();

    // JSON pasted into a .txt file is caught the same way.
    pickFile(new File(['[\n  {"name": "roll_kp"}\n]'], 'notes.txt', { type: 'text/plain' }));
    expect(await screen.findByRole('alert')).toHaveTextContent(/looks like JSON/i);
    expect(acts.edit).not.toHaveBeenCalled();
  });

  it('rejects completely malformed files and warns on empty files', async () => {
    const acts = actions();
    render(
      <BackupView
        snapshot={snapshotOf([row(0, 'roll_kp', '0.250')])}
        actions={acts}
        busy={false}
      />,
    );

    pickFile(new File(['not a backup\nstill not valid\n'], 'bad.txt', { type: 'text/plain' }));
    const alert = await screen.findByRole('alert');
    expect(alert).toHaveTextContent(/no valid name=value parameter lines/i);
    expect(alert).toHaveTextContent(/2 malformed lines/i);
    expect(acts.edit).not.toHaveBeenCalled();

    pickFile(new File(['# comments only\n\n'], 'empty.txt', { type: 'text/plain' }));
    const status = await screen.findByRole('status');
    expect(status).toHaveClass('bp5-intent-warning');
    expect(status).toHaveTextContent(/contained no name=value parameter lines/i);
    expect(acts.edit).not.toHaveBeenCalled();
  });

  it('uses an info notice for clean restores and escalates to warning on skipped or mismatched data', async () => {
    const acts = actions();
    render(
      <BackupView
        snapshot={snapshotOf([
          row(0, 'roll_kp', '0.250'),
          row(1, 'wifi_password', 'hunter2'),
        ], 999)}
        actions={acts}
        busy={false}
      />,
    );

    pickFile(new File(['# config_hash: 999\nroll_kp=0.400\n'], 'clean.txt', { type: 'text/plain' }));
    const clean = await screen.findByRole('status');
    expect(clean).toHaveClass('bp5-intent-primary');
    expect(clean).toHaveTextContent(/1 value staged from clean\.txt/i);
    expect(acts.edit).toHaveBeenCalledWith(0, '0.400');

    pickFile(
      new File(
        ['# config_hash: 111\nroll_kp=0.500\nwifi_password=***\nremoved_param=1\nbadline\n'],
        'mixed.txt',
        { type: 'text/plain' },
      ),
    );
    const warned = await screen.findByRole('status');
    expect(warned).toHaveClass('bp5-intent-warning');
    expect(warned).toHaveTextContent(/1 value staged from mixed\.txt/i);
    expect(warned).toHaveTextContent(/111/);
    expect(warned).toHaveTextContent(/removed_param/);
    expect(warned).toHaveTextContent(/wifi_password/);
    expect(warned).toHaveTextContent(/1 line in the file was neither a comment/i);
    expect(acts.edit).toHaveBeenCalledTimes(2);
    expect(acts.edit).toHaveBeenLastCalledWith(0, '0.500');
  });

  it('reports unreadable files with an alert and stages nothing', async () => {
    const acts = actions();
    render(
      <BackupView
        snapshot={snapshotOf([row(0, 'roll_kp', '0.250')])}
        actions={acts}
        busy={false}
      />,
    );

    const unreadable = new File(['roll_kp=0.900'], 'locked.txt', { type: 'text/plain' });
    Object.defineProperty(unreadable, 'text', {
      value: () => Promise.reject(new Error('permission denied')),
    });
    pickFile(unreadable);

    const alert = await screen.findByRole('alert');
    expect(alert).toHaveTextContent(/could not be read.*permission denied/i);
    expect(alert).toHaveTextContent(/Nothing was staged/i);
    expect(acts.edit).not.toHaveBeenCalled();
  });
});
