import { render, screen } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { describe, expect, it, vi } from 'vitest';
import {
  MotorStatus,
  OUTPUT_TEST_MAX_PCT,
  OutputInfoStatus,
  OutputKind,
  OutputTestOp,
  OutputTestStatus,
  RcFlag,
  RcStatus,
  RcSwitch,
} from '../src/protocol/constants';
import type { MotorReading, RcState, Status } from '../src/protocol/messages';
import type { LiveView, MotorView, OutputView, RcView } from '../src/session/types';
import { ReceiverPanel } from '../src/ui/panels';
import { MotorSpeedPanel, OutputTestPanel, OutputsView, Sticks } from '../src/ui/views/Controls';

function rcView(over: Partial<RcView> = {}): RcView {
  return {
    state: null,
    error: null,
    atMs: null,
    watching: false,
    polls: 0,
    failed: 0,
    ...over,
  };
}

function rcState(over: Partial<RcState> = {}): RcState {
  return {
    status: RcStatus.OK,
    flags: RcFlag.LINK | RcFlag.DECODED,
    protocol: 0,
    protocolName: 'CRSF',
    channels: [1500, 1500, 1000, 1500],
    sticks: [250, -500, 0, 750],
    switches: RcSwitch.ARM_ON | RcSwitch.ANGLE,
    bytes: 1024,
    frames: 42,
    crcErrors: 1,
    rejected: 2,
    lost: 0,
    failsafeFrames: 0,
    dropped: 3,
    ...over,
  };
}

function motorReading(over: Partial<MotorReading> = {}): MotorReading {
  return {
    index: 0,
    flags: 1,
    flagNames: ['measured'],
    measured: true,
    erpm: 14000,
    rpm: 2000,
    temperature: 38,
    maxTemperature: 44,
    millivolts: 15200,
    milliamps: 3100,
    packets: 25,
    invalid: 0,
    ...over,
  };
}

function motorView(over: Partial<MotorView> = {}): MotorView {
  return {
    state: null,
    error: null,
    atMs: null,
    watching: false,
    polls: 0,
    failed: 0,
    ...over,
  };
}

function liveView(over: Partial<LiveView> = {}): LiveView {
  return {
    status: null,
    telemetry: null,
    armed: 'disarmed',
    lastSeenMs: 25,
    stale: false,
    ...over,
  };
}

describe('Sticks', () => {
  it('shows waiting and undecoded states without plotting fabricated stick dots', () => {
    const waiting = render(<Sticks rc={rcView()} />);
    expect(screen.getByText(/Waiting for the board to answer/i)).toBeInTheDocument();
    expect(screen.getAllByText('no decoded input')).toHaveLength(2);
    expect(waiting.container.querySelectorAll('circle')).toHaveLength(0);
    waiting.unmount();

    const undecoded = render(
      <Sticks rc={rcView({ state: rcState({ flags: RcFlag.LINK, sticks: [0, 0, 0, 0] }), atMs: 100 })} />,
    );
    expect(screen.getByText(/has not decoded a frame from a receiver/i)).toBeInTheDocument();
    expect(undecoded.container.querySelectorAll('circle')).toHaveLength(0);
  });

  it('draws Mode 2 gimbals and matching percentage readouts from decoded sticks', () => {
    const { container } = render(<Sticks rc={rcView({ state: rcState(), atMs: 100 })} />);
    expect(screen.getByRole('img', { name: 'Throttle and yaw: x 0%, y 50%' })).toBeInTheDocument();
    expect(screen.getByRole('img', { name: 'Pitch and roll: x 25%, y -50%' })).toBeInTheDocument();
    expect(screen.getByText('x 0% · y 50%')).toBeInTheDocument();
    expect(screen.getByText('x 25% · y -50%')).toBeInTheDocument();
    expect(container.querySelectorAll('circle')).toHaveLength(2);
  });
});

describe('ReceiverPanel', () => {
  it('starts watching on mount, stops on unmount, and surfaces errors as alerts', async () => {
    const user = userEvent.setup();
    const onWatch = vi.fn();
    const onRead = vi.fn();
    const { unmount } = render(
      <ReceiverPanel
        rc={rcView({ watching: true, error: 'link timed out', failed: 3 })}
        nowMs={1000}
        busy={false}
        onWatch={onWatch}
        onRead={onRead}
      />,
    );

    expect(onWatch).toHaveBeenCalledWith(true);
    expect(screen.getByRole('alert')).toHaveTextContent(/link timed out.*3 readings in a row/i);
    await user.click(screen.getByRole('button', { name: 'Read it again' }));
    expect(onRead).toHaveBeenCalledTimes(1);

    unmount();
    expect(onWatch).toHaveBeenLastCalledWith(false);
  });

  it('distinguishes no-receiver firmware status from an undecoded link frame', () => {
    const absent = render(
      <ReceiverPanel
        rc={rcView({ state: rcState({ status: RcStatus.NONE }), atMs: 900, polls: 1 })}
        nowMs={1000}
        busy={false}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );
    expect(screen.getByText(/This board has no receiver input/i)).toBeInTheDocument();
    absent.unmount();

    render(
      <ReceiverPanel
        rc={rcView({
          state: rcState({
            protocol: 1,
            protocolName: 'SBUS',
            flags: RcFlag.LINK | RcFlag.FAILSAFE | RcFlag.NO_INVERTER,
          }),
          atMs: 900,
          polls: 2,
        })}
        nowMs={1000}
        busy={false}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );
    expect(screen.getByText('Failsafe')).toBeInTheDocument();
    expect(screen.getByText(/no inverter in front of it/i)).toBeInTheDocument();
    expect(screen.getByText(/No decoded frame/i)).toBeInTheDocument();
    const counters = screen.getByRole('region', { name: 'Receiver counters' });
    expect(counters).toHaveAttribute('tabindex', '0');
  });
});

describe('OutputsView', () => {
  it('shows dashes rather than 0% before the board reports motor outputs', () => {
    const { container } = render(<OutputsView live={liveView()} airframe={0} onWatch={() => {}} />);
    expect(screen.getByText(/waiting for a status frame/i)).toBeInTheDocument();
    expect([...container.querySelectorAll('.map-num')].every((node) => node.textContent === '—')).toBe(true);
    expect(screen.queryAllByRole('meter')).toHaveLength(0);
  });

  it('renders live motor bars as accessible meters with armed state styling', () => {
    // Status.motors uses the wire byte scale 0..254 (see motorLevel in src/ui/units.ts).
    const status = { motors: [0, 127, 254, 64] } as unknown as Status;
    const { container } = render(
      <OutputsView live={liveView({ status, armed: 'armed' })} airframe={0} onWatch={() => {}} />,
    );
    expect(screen.getByRole('meter', { name: 'Motor 2 output' })).toHaveAttribute('aria-valuenow', '50');
    expect(screen.getByRole('meter', { name: 'Motor 3 output' })).toHaveAttribute('aria-valuenow', '100');
    expect(container.querySelectorAll('.vbar-fill.armed')).toHaveLength(4);
  });
});

describe('MotorSpeedPanel', () => {
  it('does not watch when the board lacks motor telemetry capability', () => {
    const onWatch = vi.fn();
    render(
      <MotorSpeedPanel
        motors={motorView()}
        nowMs={1000}
        busy={false}
        reason="this board does not answer `motor telemetry`"
        onWatch={onWatch}
        onRead={() => {}}
      />,
    );
    expect(onWatch).not.toHaveBeenCalled();
    expect(screen.getByText(/No board can read its ESCs yet/i)).toBeInTheDocument();
  });

  it('renders error, NONE, empty OK, and measured telemetry states distinctly', async () => {
    const user = userEvent.setup();
    const onWatch = vi.fn();
    const onRead = vi.fn();
    const first = render(
      <MotorSpeedPanel
        motors={motorView({ error: 'timeout', failed: 2, watching: true })}
        nowMs={1000}
        busy={false}
        reason={null}
        onWatch={onWatch}
        onRead={onRead}
      />,
    );
    expect(onWatch).toHaveBeenCalledWith(true);
    expect(screen.getByRole('alert')).toHaveTextContent(/timeout.*2 reads in a row/i);
    await user.click(screen.getByRole('button', { name: 'Read it again' }));
    expect(onRead).toHaveBeenCalledTimes(1);
    first.unmount();
    expect(onWatch).toHaveBeenLastCalledWith(false);

    const none = render(
      <MotorSpeedPanel
        motors={motorView({ state: { status: MotorStatus.NONE, count: 0, poles: 0, motors: [] }, atMs: 900, polls: 1 })}
        nowMs={1000}
        busy={false}
        reason={null}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );
    expect(screen.getByText(/cannot read its ESCs\. This does not mean the motors are stopped/i)).toBeInTheDocument();
    none.unmount();

    const empty = render(
      <MotorSpeedPanel
        motors={motorView({ state: { status: MotorStatus.OK, count: 0, poles: 0, motors: [] }, atMs: 900, polls: 1 })}
        nowMs={1000}
        busy={false}
        reason={null}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );
    expect(screen.getByText(/0 ESC telemetry channels/i)).toBeInTheDocument();
    empty.unmount();

    render(
      <MotorSpeedPanel
        motors={motorView({
          state: {
            status: MotorStatus.OK,
            count: 3,
            poles: 0,
            motors: [
              motorReading({ index: 0, measured: false, erpm: 0, rpm: null }),
              motorReading({ index: 1, rpm: null, millivolts: 15200 }),
              motorReading({ index: 2, rpm: 2000, millivolts: 15800 }),
            ],
          },
          atMs: 900,
          polls: 3,
        })}
        nowMs={1000}
        busy={false}
        reason={null}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );
    expect(screen.getByRole('region', { name: 'Measured motor speed' })).toHaveAttribute('tabindex', '0');
    expect(screen.getByText('no telemetry heard from this ESC')).toBeInTheDocument();
    expect(screen.getByText(/not reported — the board knows no pole count/i)).toBeInTheDocument();
    expect(screen.getByText('15.20 V')).toBeInTheDocument();
    expect(screen.getByText('2,000')).toBeInTheDocument();
  });
});

describe('OutputTestPanel accessibility and empty/error states', () => {
  const baseView = (over: Partial<OutputView> = {}): OutputView => ({
    list: {
      status: OutputInfoStatus.OK,
      count: 1,
      motors: 1,
      servos: 0,
      capPct: OUTPUT_TEST_MAX_PCT,
      outputs: [{ kind: OutputKind.MOTOR, kindName: 'motor', index: 0, reversed: false, trimUs: null, travelUs: null }],
    },
    error: null,
    atMs: 100,
    listing: false,
    test: null,
    holding: null,
    untilMs: null,
    testError: null,
    ...over,
  });

  it('explains the armed/unknown lock and associates Hold to run buttons and level input with labels', () => {
    render(
      <OutputTestPanel
        outputs={baseView({
          error: 'output list read failed',
          testError: 'hold command failed',
          test: {
            status: OutputTestStatus.STOPPED,
            op: OutputTestOp.STOP,
            opName: 'stop',
            kind: OutputKind.MOTOR,
            index: 0,
            levelPct: 0,
            remainingMs: 0,
            statusText: 'stopped',
            kindName: 'motor',
          },
        })}
        busy={false}
        reason={null}
        disarmed={false}
        onRefresh={() => {}}
        onTest={() => {}}
        onStop={() => {}}
      />,
    );

    expect(screen.getByText(/Outputs are locked until the board reports disarmed/i)).toBeInTheDocument();
    const alerts = screen.getAllByRole('alert');
    expect(alerts.map((el) => el.textContent)).toEqual(['output list read failed', 'hold command failed']);
    expect(screen.getByRole('status')).toHaveTextContent('stopped');

    const hold = screen.getByRole('button', { name: 'Hold to run' });
    expect(hold).toBeDisabled();
    expect(hold).toHaveAttribute('title', 'Disabled until the board reports disarmed');
    expect(hold).toHaveAccessibleDescription('motor 1');

    const level = screen.getByLabelText('level');
    expect(level).toHaveAccessibleDescription(/caps this at/i);
    expect(screen.getByRole('region', { name: 'Outputs' })).toHaveAttribute('tabindex', '0');
  });

  it('shows an explicit empty-list message when the board reports OK with 0 outputs', () => {
    render(
      <OutputTestPanel
        outputs={baseView({
          list: {
            status: OutputInfoStatus.OK,
            count: 0,
            motors: 0,
            servos: 0,
            capPct: OUTPUT_TEST_MAX_PCT,
            outputs: [],
          },
        })}
        busy={false}
        reason={null}
        disarmed
        onRefresh={() => {}}
        onTest={() => {}}
        onStop={() => {}}
      />,
    );

    expect(screen.getByText(/empty output list \(0 outputs\)/i)).toBeInTheDocument();
  });
});
