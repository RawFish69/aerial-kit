import { render, screen, waitFor, within } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { PreflightVerdict } from '../src/protocol/constants';
import type { Status } from '../src/protocol/messages';
import type { PreflightView as PreflightState } from '../src/session/types';
import { App } from '../src/ui/App';
import { ArmingPanel } from '../src/ui/panels';
import { PreflightView } from '../src/ui/views/Preflight';
import { BoardLink, LinkTransport, makeBoard } from './helpers';

afterEach(() => {
  vi.unstubAllGlobals();
});

function preflightState(over: Partial<PreflightState> = {}): PreflightState {
  return {
    lines: [],
    declared: null,
    error: null,
    atMs: null,
    reading: false,
    ...over,
  };
}

describe('PreflightView warning and error states', () => {
  it('disables reads and shows the board reason when preflight is unsupported', () => {
    render(
      <PreflightView
        preflight={preflightState()}
        nowMs={1000}
        busy={false}
        reason="this board does not answer `preflight`"
        onRead={vi.fn()}
      />,
    );
    expect(screen.getByRole('button', { name: 'Read it again' })).toBeDisabled();
    expect(screen.getByText(/this board does not answer `preflight`\./)).toBeInTheDocument();
    expect(screen.getByText(/Same checklist as/)).toBeInTheDocument();
  });

  it('keeps partial lines visible under a read error notice', () => {
    render(
      <PreflightView
        preflight={preflightState({
          error: 'preflight timed out after line 1',
          atMs: 900,
          lines: [
            { index: 0, name: 'clock', verdict: PreflightVerdict.PASS, detail: 'clock: crystal ok' },
          ],
        })}
        nowMs={1000}
        busy={false}
        reason={null}
        onRead={vi.fn()}
      />,
    );
    expect(screen.getByText('preflight timed out after line 1')).toBeInTheDocument();
    expect(screen.getByText('clock: crystal ok')).toBeInTheDocument();
  });

  it('distinguishes unread, empty reply, count mismatch, and mixed FAIL/PASS/FACT verdicts', () => {
    const { container, rerender } = render(
      <PreflightView preflight={preflightState()} nowMs={1000} busy={false} reason={null} onRead={vi.fn()} />,
    );
    expect(screen.getByText(/Nothing read yet/)).toBeInTheDocument();

    rerender(
      <PreflightView preflight={preflightState({ atMs: 1000, lines: [] })} nowMs={1000} busy={false} reason={null} onRead={vi.fn()} />,
    );
    expect(screen.getByText(/has no checklist/)).toBeInTheDocument();

    rerender(
      <PreflightView
        preflight={preflightState({
          atMs: 900,
          declared: 5,
          lines: [
            { index: 0, name: 'config', verdict: PreflightVerdict.FAIL, detail: 'config: CRC mismatch' },
            { index: 1, name: 'clock', verdict: PreflightVerdict.PASS, detail: 'clock: crystal ok' },
            { index: 2, name: 'gps', verdict: PreflightVerdict.FACT, detail: 'gps: no receiver fitted' },
          ],
        })}
        nowMs={1000}
        busy={false}
        reason={null}
        onRead={vi.fn()}
      />,
    );

    expect(screen.getByText('1 to act on, read 0s ago')).toBeInTheDocument();
    expect(screen.getByText(/had 5 lines and this walk assembled 3/)).toBeInTheDocument();
    expect(container.querySelector('.preflight-count.verdict-0')).not.toHaveClass('is-zero');
    expect(container.querySelector('.preflight-count.verdict-1')).toHaveTextContent('1 ok');
    expect(container.querySelector('.preflight-count.verdict-2')).toHaveTextContent('1 reading');
    expect(container.querySelector('.preflight-lines li.verdict-0')).toHaveTextContent('config: CRC mismatch');
    expect(container.querySelector('.preflight-lines li.verdict-1')).toHaveTextContent('clock: crystal ok');
    expect(container.querySelector('.preflight-lines li.verdict-2')).toHaveTextContent('gps: no receiver fitted');
  });
});

describe('ArmingPanel and Preflight tab integration', () => {
  it('flags stale status alongside reported arming blockers', () => {
    const status: Status = {
      flightState: 0,
      linkLive: 0,
      gpsFixType: 0,
      gpsSatellites: 0,
      rollDeg: 0,
      pitchDeg: 0,
      yawDeg: 0,
      lat: 0,
      lon: 0,
      motors: [0, 0, 0, 0],
      arming: { flags: (1 << 5) | (1 << 7), requested: true, throttlePct: 28, tiltDeg: 35 },
    };
    render(
      <ArmingPanel
        live={{ status, telemetry: null, armed: 'unknown', lastSeenMs: 4200, stale: true }}
      />,
    );
    expect(screen.getByText(/2 things in the way/)).toBeInTheDocument();
    expect(screen.getByText(/at 28 per cent/)).toBeInTheDocument();
    expect(screen.getByText(/35 degrees from level/)).toBeInTheDocument();
    expect(screen.getByText(/gone quiet since/)).toBeInTheDocument();
  });

  it('tracks armed banner state live on the Preflight tab in Demo mode', async () => {
    const user = userEvent.setup();
    const board = makeBoard();
    const transport = new LinkTransport(new BoardLink(board));
    render(<App simulation={{ demo: () => transport }} />);

    await user.click(screen.getByRole('button', { name: 'Open demo' }));
    await screen.findByText('aerialkit-demo');
    await user.click(screen.getByRole('button', { name: 'Preflight' }));
    await user.click(screen.getByRole('button', { name: 'Read it again' }));
    expect(await screen.findByText(/Nothing is in the way/)).toBeInTheDocument();
    expect(document.querySelector('.topbar .armed')).toHaveClass('is-disarmed');

    board.setArmed(true);
    await waitFor(() => {
      expect(document.querySelector('.topbar .armed')).toHaveClass('is-armed');
    }, { timeout: 5000 });
    expect(screen.getByText('Armed')).toBeInTheDocument();

    board.setArmed(false);
    await waitFor(() => {
      expect(document.querySelector('.topbar .armed')).toHaveClass('is-disarmed');
    }, { timeout: 5000 });
  }, 20000);
});

describe('web simulator /sim/ portal link', () => {
  it('renders a semantic /sim/ link across idle device tabs and hides it once connected', async () => {
    const user = userEvent.setup();
    const board = makeBoard();
    const transport = new LinkTransport(new BoardLink(board));
    render(<App simulation={{ demo: () => transport }} />);

    const nav = screen.getByRole('group', { name: 'Device' });
    const simLink = within(nav).getByRole('link', { name: 'Simulator' });
    expect(simLink).toHaveAttribute('href', '/sim/');
    expect(simLink).toHaveAttribute('title', 'Open the AerialKit Web Flight Simulator');

    // Still reachable from Radio module and Flash firmware pages before connecting.
    await user.click(screen.getByRole('button', { name: 'Radio module' }));
    expect(within(screen.getByRole('group', { name: 'Device' })).getByRole('link', { name: 'Simulator' }))
      .toHaveAttribute('href', '/sim/');

    await user.click(screen.getByRole('button', { name: 'Flash firmware' }));
    expect(within(screen.getByRole('group', { name: 'Device' })).getByRole('link', { name: 'Simulator' }))
      .toHaveAttribute('href', '/sim/');

    // Hidden while connected to a flight controller.
    await user.click(screen.getByRole('button', { name: 'Flight controller' }));
    await user.click(screen.getByRole('button', { name: 'Open demo' }));
    await screen.findByText('aerialkit-demo');
    expect(screen.queryByRole('link', { name: 'Simulator' })).toBeNull();
  }, 20000);

  it('uses a compact Sim label with accessible name Simulator on phone viewports', () => {
    vi.stubGlobal('matchMedia', (query: string) => ({
      matches: query.startsWith('(max-width'),
      addEventListener: () => {},
      removeEventListener: () => {},
    }));
    render(<App />);
    const link = screen.getByRole('link', { name: 'Simulator' });
    expect(link).toHaveTextContent('Sim');
    expect(link).toHaveAttribute('href', '/sim/');
  });
});
