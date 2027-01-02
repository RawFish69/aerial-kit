import { render, screen, within } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { describe, expect, it, vi } from 'vitest';
import { LogSource } from '../src/protocol/constants';
import type { LogRecord } from '../src/protocol/messages';
import type { LogView } from '../src/session/types';
import { BlackboxView } from '../src/ui/views/Blackbox';

function record(index: number, over: Partial<LogRecord> = {}): LogRecord {
  return {
    index,
    timeMs: index * 4,
    gyro: [10, -20, 5],
    accel: [0, 15, 980],
    rollDeg: index * 2 - 4,
    pitchDeg: 1.5,
    yawDeg: 0,
    altMm: 1000 + index * 50,
    stick: [0, 100, -50, 400],
    torque: [12, -8, 3],
    motors: [100, 120, 110, 130],
    state: 2,
    flags: 0,
    lat: 0,
    lon: 0,
    gyroFiltered: [8, -18, 5],
    notchHz: [240, 250, 0],
    notchEngaged: [1, 1, 0],
    timeUs: index * 4000,
    rateSetpoint: [20, -10, 0],
    pidP: [10, -5, 1],
    pidI: [2, 1, 0],
    pidD: [-3, 2, 0],
    vbatMv: 15800 - index * 10,
    supervisorState: 1,
    supervisorReason: 0,
    shadowTorque: [9, -6, 2],
    ...over,
  };
}

function logView(over: Partial<LogView> = {}): LogView {
  return {
    wanted: null,
    source: null,
    count: null,
    error: null,
    atMs: null,
    records: [],
    total: null,
    done: 0,
    reading: false,
    holes: [],
    mode: null,
    ...over,
  };
}

function renderBlackbox(
  over: Partial<LogView> = {},
  props: Partial<Parameters<typeof BlackboxView>[0]> = {},
) {
  const onSelect = vi.fn();
  const onRefreshCount = vi.fn();
  const onRead = vi.fn();
  const onStream = vi.fn();
  const onStop = vi.fn();
  const view = render(
    <BlackboxView
      log={logView(over)}
      busy={false}
      nowMs={1000}
      streamReason={null}
      onSelect={onSelect}
      onRefreshCount={onRefreshCount}
      onRead={onRead}
      onStream={onStream}
      onStop={onStop}
      {...props}
    />,
  );
  return { ...view, onSelect, onRefreshCount, onRead, onStream, onStop };
}

describe('BlackboxView', () => {
  it('distinguishes unselected, empty, and unread log states accurately', () => {
    const unselected = renderBlackbox();
    expect(screen.getByText(/pick a log above to plot traces/i)).toBeInTheDocument();
    expect(screen.getByRole('button', { name: /Read the log/ })).toBeDisabled();
    expect(screen.getByRole('button', { name: /Stream the log/ })).toBeDisabled();
    unselected.unmount();

    const empty = renderBlackbox({ source: LogSource.FAST, wanted: LogSource.FAST, count: 0, atMs: 900 });
    expect(screen.getByText(/selected log is empty \(0 records\)/i)).toBeInTheDocument();
    expect(screen.getByRole('button', { name: /Read all 0/ })).toBeDisabled();
    empty.unmount();

    const unread = renderBlackbox({ source: LogSource.FAST, wanted: LogSource.FAST, count: 24, atMs: 900 });
    expect(screen.getByText(/click Read or Stream above to plot traces/i)).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Read all 24' })).toBeEnabled();
    expect(screen.getByRole('button', { name: 'Stream all 24' })).toBeEnabled();
    unread.unmount();

    renderBlackbox(
      { source: LogSource.FAST, wanted: LogSource.FAST, count: 24, atMs: 900 },
      { streamReason: 'this board does not answer `log stream`' },
    );
    expect(screen.getByText(/click Read above to plot traces/i)).toBeInTheDocument();
    const stream = screen.getByRole('button', { name: 'Stream all 24' });
    expect(stream).toBeDisabled();
    expect(stream).toHaveAttribute('title', 'this board does not answer `log stream`');
  });

  it('highlights only the board-confirmed source and announces errors as alerts', async () => {
    const user = userEvent.setup();
    const { onSelect } = renderBlackbox({
      source: LogSource.FAST,
      wanted: LogSource.FLASH,
      count: 384,
      atMs: 900,
      error: 'board refused flash log',
    });

    const sourceGroup = screen.getByRole('group', { name: 'Log source' });
    const fastBtn = within(sourceGroup).getByRole('button', { name: 'fast' });
    const flashBtn = within(sourceGroup).getByRole('button', { name: 'flash' });
    expect(fastBtn).toHaveAttribute('aria-pressed', 'true');
    expect(flashBtn).toHaveAttribute('aria-pressed', 'false');
    expect(flashBtn).toHaveClass('bp5-outlined');

    expect(screen.getByRole('alert')).toHaveTextContent('board refused flash log');

    await user.click(flashBtn);
    expect(onSelect).toHaveBeenCalledWith(LogSource.FLASH);
  });

  it('validates the record count input inline and passes valid counts to Read and Stream', async () => {
    const user = userEvent.setup();
    const { onRead, onStream } = renderBlackbox({
      source: LogSource.FAST,
      wanted: LogSource.FAST,
      count: 100,
      atMs: 950,
    });

    const input = screen.getByLabelText('records to read');
    await user.type(input, '0');
    expect(input).toHaveAttribute('aria-invalid', 'true');
    expect(screen.getByRole('alert')).toHaveTextContent(/positive record count/i);
    expect(screen.getByRole('button', { name: 'Read 0' })).toBeDisabled();
    expect(screen.getByRole('button', { name: 'Stream 0' })).toBeDisabled();

    await user.clear(input);
    await user.type(input, '12');
    expect(input).toHaveAttribute('aria-invalid', 'false');
    await user.click(screen.getByRole('button', { name: 'Read 12' }));
    await user.click(screen.getByRole('button', { name: 'Stream 12' }));
    expect(onRead).toHaveBeenCalledWith(12);
    expect(onStream).toHaveBeenCalledWith(12);
  });

  it('shows a labelled progressbar and stop control while reading', async () => {
    const user = userEvent.setup();
    const { onStop } = renderBlackbox({
      source: LogSource.FLASH,
      wanted: LogSource.FLASH,
      count: 5040,
      reading: true,
      mode: 'stream',
      done: 120,
      total: 500,
      atMs: 990,
    });

    const bar = screen.getByRole('progressbar', { name: 'Log read progress' });
    expect(bar).toHaveAttribute('aria-valuenow', '120');
    expect(bar).toHaveAttribute('aria-valuemax', '500');
    expect(screen.getByText(/120 of 500 pushed by the board, of 5040 the board holds/i)).toBeInTheDocument();

    await user.click(screen.getByRole('button', { name: 'Stop' }));
    expect(onStop).toHaveBeenCalledTimes(1);
  });

  it('breaks polylines at gaps, renders a dot for single-record runs, and draws axis ticks', () => {
    const { container } = renderBlackbox({
      source: LogSource.FAST,
      wanted: LogSource.FAST,
      count: 5,
      done: 5,
      total: 5,
      mode: 'get',
      holes: [2],
      records: [record(0), record(1), record(3)],
      atMs: 990,
    });

    const statuses = screen.getAllByRole('status').map((el) => el.textContent);
    expect(statuses.some((text) => /refused 1 of them/i.test(text ?? ''))).toBe(true);
    expect(statuses.some((text) => /board refused 1 record/i.test(text ?? ''))).toBe(true);

    const svg = container.querySelector('svg.bb-chart-svg')!;
    expect(svg).toHaveAttribute('aria-label', expect.stringMatching(/Attitude over records #0 to #3/));
    // Records 0,1 form one polyline per axis (3 axes -> 3 polylines); record 3 is a lone dot per axis (3 circles).
    expect(svg.querySelectorAll('polyline')).toHaveLength(3);
    expect(svg.querySelectorAll('circle')).toHaveLength(3);
    // Dashed gap line for record #2 carries a title tooltip.
    expect(svg.querySelector('line title')?.textContent).toBe('Gap at record #2');
    // Y-axis ticks include zero because roll goes from -4 to +2, plus #0 / #3 x-axis labels.
    const labels = [...svg.querySelectorAll('text.bb-chart-axis-text')].map((el) => el.textContent);
    expect(labels).toContain('0');
    expect(labels).toContain('#0');
    expect(labels).toContain('#3');

    // Records table wrapper is keyboard scrollable.
    const tableScroll = screen.getByRole('region', { name: 'Blackbox records' });
    expect(tableScroll).toHaveAttribute('tabindex', '0');
  });

  it('distinguishes stream-reported holes from refused get replies and explains absent older-firmware fields', async () => {
    const user = userEvent.setup();
    renderBlackbox({
      source: LogSource.FAST,
      wanted: LogSource.FAST,
      count: 4,
      done: 4,
      total: 4,
      mode: 'stream',
      holes: [1],
      records: [
        record(0, {
          gyroFiltered: null,
          notchHz: null,
          notchEngaged: null,
          timeUs: null,
          rateSetpoint: null,
          pidP: null,
          pidI: null,
          pidD: null,
          vbatMv: null,
          supervisorState: null,
          supervisorReason: null,
          shadowTorque: null,
        }),
        record(2, {
          gyroFiltered: null,
          notchHz: null,
          notchEngaged: null,
          timeUs: null,
          rateSetpoint: null,
          pidP: null,
          pidI: null,
          pidD: null,
          vbatMv: null,
          supervisorState: null,
          supervisorReason: null,
          shadowTorque: null,
        }),
      ],
      atMs: 990,
    });

    expect(screen.getByText(/board reported 1 hole in this range/i)).toBeInTheDocument();
    expect(screen.getByText(/No notch fields in these records/i)).toBeInTheDocument();

    const seriesGroup = screen.getByRole('group', { name: 'Trace series' });
    const shadowBtn = within(seriesGroup).getByRole('button', { name: 'Shadow controller' });
    await user.click(shadowBtn);
    expect(shadowBtn).toHaveAttribute('aria-pressed', 'true');
    expect(screen.getByText(/None of this series’ fields are in the records/i)).toBeInTheDocument();
    expect(screen.getByText(/firmware is older than these fields/i)).toBeInTheDocument();
  });

  it('reports engaged, idle, and contradictory notch states honestly', () => {
    renderBlackbox({
      source: LogSource.FAST,
      wanted: LogSource.FAST,
      count: 1,
      done: 1,
      total: 1,
      mode: 'get',
      records: [record(0, { notchHz: [0, 260, 0], notchEngaged: [0, 1, 1] })],
      atMs: 990,
    });

    expect(screen.getByText(/0 Hz, no notch engaged yet/i)).toBeInTheDocument();
    expect(screen.getByText('260 Hz')).toBeInTheDocument();
    expect(screen.getByText(/engaged with a centre of zero/i)).toBeInTheDocument();
  });

  it('caps the records table at 200 rows and states that the chart keeps all of them', () => {
    const many = Array.from({ length: 205 }, (_, i) => record(i));
    renderBlackbox({
      source: LogSource.FAST,
      wanted: LogSource.FAST,
      count: 205,
      done: 205,
      total: 205,
      mode: 'stream',
      records: many,
      atMs: 990,
    });

    const table = screen.getByRole('region', { name: 'Blackbox records' }).querySelector('table tbody')!;
    expect(table.querySelectorAll('tr')).toHaveLength(200);
    expect(screen.getByText(/Showing the first 200 of 205\. The chart has all of them\./)).toBeInTheDocument();
  });
});
