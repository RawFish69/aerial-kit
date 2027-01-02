import { render, screen, waitFor, within } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { describe, expect, it, vi } from 'vitest';
import { AerialKitClient } from '../src/protocol/client';
import type { Status } from '../src/protocol/messages';
import { MspBoard } from '../src/session/foreign';
import { MavBoard } from '../src/session/mavlink';
import type { LiveView } from '../src/session/types';
import { App } from '../src/ui/App';
import { ForeignWorkspace } from '../src/ui/foreign';
import { MavWorkspace } from '../src/ui/mavlink';
import {
  AttitudeView,
  DEMO_AIRFRAME_PRESETS,
  fallbackModelLabel,
  viewportThemePalette,
} from '../src/ui/views/Attitude';
import { BoardLink, LinkTransport, makeBoard } from './helpers';
import { MavFixtureTransport } from './mavlink-link';
import { FixtureTransport } from './msp-link';

function makeStatus(over: Partial<Status> = {}): Status {
  return {
    flightState: 0,
    linkLive: 1,
    gpsFixType: 0,
    gpsSatellites: 0,
    rollDeg: 12.5,
    pitchDeg: -4.2,
    yawDeg: 90,
    lat: 0,
    lon: 0,
    motors: [0, 0, 0, 0],
    arming: null,
    ...over,
  };
}

function makeLive(over: Partial<LiveView> = {}): LiveView {
  return {
    status: makeStatus(),
    telemetry: null,
    armed: 'disarmed',
    lastSeenMs: 25,
    stale: false,
    ...over,
  };
}

describe('AttitudeView HUD and theme palettes', () => {
  it('resolves clear fallback labels for every firmware airframe code', () => {
    expect(fallbackModelLabel(null)).toBe('Airframe unknown — drawn as a quad X');
    expect(fallbackModelLabel(0)).toBe('Quad X');
    expect(fallbackModelLabel(1)).toBe('Flying wing');
    expect(fallbackModelLabel(2)).toBe('Quad X (1234)');
    expect(fallbackModelLabel(3)).toBe('Quad +');
    expect(fallbackModelLabel(4)).toBe('Y4');
    expect(fallbackModelLabel(5)).toBe('V-tail quad');
    expect(fallbackModelLabel(6)).toBe('Tricopter');
    expect(fallbackModelLabel(7)).toBe('Flying wing, single motor');
    expect(fallbackModelLabel(99)).toBe('Airframe 99');
  });

  it('selects distinct lighting, grid, north arrow, and shadow palettes per theme', () => {
    const dark = viewportThemePalette('modern');
    const fallback = viewportThemePalette(undefined);
    const light = viewportThemePalette('modern light');
    const classic = viewportThemePalette('classic');
    const og = viewportThemePalette('classic og');

    expect(dark.id).toBe('modern-dark');
    expect(fallback).toEqual(dark);
    expect(light.id).toBe('modern-light');
    expect(classic.id).toBe('classic');
    expect(og.id).toBe('classic');

    // Dark Modern uses a stronger rim + fill to separate dark carbon meshes from the dark studio.
    expect(dark.rimIntensity).toBeGreaterThan(light.rimIntensity);
    expect(dark.fillIntensity).toBeGreaterThan(light.fillIntensity);
    expect(dark.shadowOpacity).toBeGreaterThan(light.shadowOpacity);
    expect(dark.gridCenter).not.toBe(light.gridCenter);
    expect(dark.northColor).not.toBe(light.northColor);
  });

  it('shows the attitude status tag and active model caption, resetting when airframe changes', () => {
    const onWatch = vi.fn();
    const { container, rerender, unmount } = render(
      <AttitudeView live={makeLive({ status: null })} airframe={0} onWatch={onWatch} />,
    );

    expect(onWatch).toHaveBeenCalledWith(true);
    expect(screen.getByText('No attitude yet')).toBeInTheDocument();
    const modelTag = container.querySelector('.viewport-model');
    expect(modelTag).not.toBeNull();
    expect(modelTag).toHaveTextContent('Quad X');
    expect(modelTag).toHaveAttribute('data-model-source', 'fallback');

    rerender(<AttitudeView live={makeLive()} airframe={1} onWatch={onWatch} />);
    expect(screen.getByText('Live, 20 Hz')).toBeInTheDocument();
    expect(container.querySelector('.viewport-model')).toHaveTextContent('Flying wing');

    rerender(<AttitudeView live={makeLive({ stale: true })} airframe={7} onWatch={onWatch} />);
    expect(screen.getByText('Board stopped answering')).toBeInTheDocument();
    expect(container.querySelector('.viewport-model')).toHaveTextContent('Flying wing, single motor');

    // Keep pitch ladder labels on the dedicated horizon ink token and heading strip on surface ink.
    expect(container.querySelectorAll('.horizon-ladder-num').length).toBeGreaterThan(0);
    expect(container.querySelectorAll('.horizon-num').length).toBeGreaterThan(0);

    unmount();
    expect(onWatch).toHaveBeenLastCalledWith(false);
  });

  it('shows the Demo airframe switcher only when provided, tracks active state, and honors disabled state', async () => {
    const user = userEvent.setup();
    const onWatch = vi.fn();
    const onSelect = vi.fn();

    const { rerender } = render(
      <AttitudeView live={makeLive()} airframe={0} onWatch={onWatch} />,
    );
    expect(screen.queryByRole('group', { name: 'Demo airframe preview' })).toBeNull();

    rerender(
      <AttitudeView
        live={makeLive()}
        airframe={0}
        onWatch={onWatch}
        onSelectDemoAirframe={onSelect}
      />,
    );
    const group = screen.getByRole('group', { name: 'Demo airframe preview' });
    expect(DEMO_AIRFRAME_PRESETS.map((p) => p.airframe)).toEqual([0, 1, 7]);
    const q5 = within(group).getByRole('button', { name: 'AK Q5 Mk1' });
    const w2 = within(group).getByRole('button', { name: 'AK W2 Mk1' });
    const w1 = within(group).getByRole('button', { name: 'AK W1 Mk1' });

    expect(q5).toHaveAttribute('aria-pressed', 'true');
    expect(w2).toHaveAttribute('aria-pressed', 'false');
    expect(w1).toHaveAttribute('aria-pressed', 'false');

    await user.click(w2);
    expect(onSelect).toHaveBeenCalledWith(1);
    await user.click(w1);
    expect(onSelect).toHaveBeenCalledWith(7);

    rerender(
      <AttitudeView
        live={makeLive()}
        airframe={3}
        onWatch={onWatch}
        onSelectDemoAirframe={onSelect}
        demoSwitchDisabled
        demoSwitchReason="Disarm the board first"
      />,
    );
    for (const name of ['AK Q5 Mk1', 'AK W2 Mk1', 'AK W1 Mk1']) {
      const btn = screen.getByRole('button', { name });
      expect(btn).toBeDisabled();
      expect(btn).toHaveAttribute('aria-pressed', 'false');
      expect(btn).toHaveAttribute('title', 'Disarm the board first');
    }
  });

  it('updates horizon, readouts, viewport tools, and heading lock controls from live attitude', async () => {
    const user = userEvent.setup();
    const { container, rerender } = render(
      <AttitudeView live={makeLive({ status: null })} airframe={0} onWatch={vi.fn()} />,
    );

    expect(screen.getByRole('img', { name: /3D view of the airframe/ })).toBeInTheDocument();
    expect(container.querySelector('.viewport-hint')).toHaveTextContent('Drag to rotate');
    expect(screen.getByRole('button', { name: 'Zero heading' })).toBeDisabled();
    expect(screen.getByRole('figure', { name: 'Horizon: roll 0 degrees, pitch 0 degrees, heading 0' })).toBeInTheDocument();
    expect(container.querySelector('.att-trace canvas')).not.toBeNull();

    rerender(
      <AttitudeView
        live={makeLive({ status: makeStatus({ rollDeg: 15.2, pitchDeg: -6.8, yawDeg: 120 }) })}
        airframe={0}
        onWatch={vi.fn()}
      />,
    );

    expect(screen.getByRole('figure', { name: 'Horizon: roll 15 degrees, pitch -7 degrees, heading 120' })).toBeInTheDocument();
    expect(screen.getByText('15.2')).toBeInTheDocument();
    expect(screen.getByText('-6.8')).toBeInTheDocument();
    expect(screen.getByText('120.0')).toBeInTheDocument();

    const zeroBtn = screen.getByRole('button', { name: 'Zero heading' });
    expect(zeroBtn).toBeEnabled();
    await user.click(zeroBtn);
    expect(screen.getByText('0.0')).toBeInTheDocument();
    expect(screen.getByRole('figure', { name: 'Horizon: roll 15 degrees, pitch -7 degrees, heading 0' })).toBeInTheDocument();

    const hideBtn = screen.getByRole('button', { name: 'Hide heading' });
    expect(hideBtn).toHaveAttribute('aria-pressed', 'false');
    await user.click(hideBtn);
    expect(screen.getByRole('button', { name: 'Showing roll and pitch only' })).toHaveAttribute('aria-pressed', 'true');

    const spinBtn = screen.getByRole('button', { name: 'Spin props' });
    expect(spinBtn).toHaveAttribute('aria-pressed', 'false');
    await user.click(spinBtn);
    expect(spinBtn).toHaveAttribute('aria-pressed', 'true');
  });
});

describe('Demo airframe preview switcher isolation and consistency', () => {
  it('switches AK Q5 Mk1, AK W2 Mk1, and AK W1 Mk1 end-to-end in Demo mode across Attitude, Outputs, and Preflight', async () => {
    const user = userEvent.setup();
    const board = makeBoard();
    const transport = new LinkTransport(new BoardLink(board));
    render(<App simulation={{ demo: () => transport }} />);

    await user.click(screen.getByRole('button', { name: 'Open demo' }));
    const switcher = await screen.findByRole('group', { name: 'Demo airframe preview' });
    await waitFor(() => {
      expect(within(switcher).getByRole('button', { name: 'AK Q5 Mk1' })).not.toBeDisabled();
    });
    expect(within(switcher).getByRole('button', { name: 'AK Q5 Mk1' })).toHaveAttribute('aria-pressed', 'true');
    expect(document.querySelector('.viewport-model')).toHaveTextContent('Quad X');

    // Read preflight once so later Demo airframe switches must keep it in sync automatically.
    await user.click(screen.getByRole('button', { name: 'Preflight' }));
    await user.click(screen.getByRole('button', { name: 'Read it again' }));
    expect(await screen.findByText('airframe 0: the quad-x mix and a quadrotor return')).toBeInTheDocument();
    expect(screen.getByText('outputs: 4 motors, 2 servos on this board, and the mix needs 4 and 0')).toBeInTheDocument();

    // Switch to AK W2 Mk1 (airframe 1): twin flying wing.
    await user.click(screen.getByRole('button', { name: 'Attitude' }));
    await user.click(within(screen.getByRole('group', { name: 'Demo airframe preview' })).getByRole('button', { name: 'AK W2 Mk1' }));
    await waitFor(() => {
      expect(document.querySelector('.viewport-model')).toHaveTextContent('Flying wing');
    });
    expect(screen.getByRole('button', { name: 'AK W2 Mk1' })).toHaveAttribute('aria-pressed', 'true');

    // Verify Outputs layout & motor telemetry count match twin wing (2 motors).
    await user.click(screen.getByRole('button', { name: 'Motors & Servos' }));
    expect(await screen.findByText('Flying wing')).toBeInTheDocument();
    expect(document.querySelectorAll('.outputs-map svg g')).toHaveLength(2);
    await waitFor(() => {
      expect(document.querySelectorAll('.panel table.bp5-html-table tbody tr')).toHaveLength(2);
    });

    // Verify Preflight automatically refreshed for airframe 1.
    await user.click(screen.getByRole('button', { name: 'Preflight' }));
    expect(await screen.findByText('airframe 1: the elevon-wing mix and a fixed wing return')).toBeInTheDocument();
    expect(screen.getByText('outputs: 4 motors, 2 servos on this board, and the mix needs 2 and 2')).toBeInTheDocument();

    // Switch to AK W1 Mk1 (airframe 7): single flying wing.
    await user.click(screen.getByRole('button', { name: 'Attitude' }));
    await user.click(within(screen.getByRole('group', { name: 'Demo airframe preview' })).getByRole('button', { name: 'AK W1 Mk1' }));
    await waitFor(() => {
      expect(document.querySelector('.viewport-model')).toHaveTextContent('Flying wing, single motor');
    });
    expect(screen.getByRole('button', { name: 'AK W1 Mk1' })).toHaveAttribute('aria-pressed', 'true');

    // Verify armed status motor slots reflect single-motor airframe.
    board.setArmed(true);
    const statusClient = new AerialKitClient(new BoardLink(board));
    try {
      const status = await statusClient.status();
      expect(status.motors[0]).toBeGreaterThan(0);
      expect(status.motors.slice(1)).toEqual([0, 0, 0]);
    } finally {
      statusClient.close();
    }
    board.setArmed(false);

    await user.click(screen.getByRole('button', { name: 'Motors & Servos' }));
    expect(await screen.findByText('Flying wing, single motor')).toBeInTheDocument();
    expect(document.querySelectorAll('.outputs-map svg g')).toHaveLength(1);
    await waitFor(() => {
      expect(document.querySelectorAll('.panel table.bp5-html-table tbody tr')).toHaveLength(1);
    });

    await user.click(screen.getByRole('button', { name: 'Preflight' }));
    expect(await screen.findByText('airframe 7: the elevon-wing-single mix and a fixed wing return')).toBeInTheDocument();
    expect(screen.getByText('outputs: 4 motors, 2 servos on this board, and the mix needs 1 and 2')).toBeInTheDocument();

    // Switch back to AK Q5 Mk1 (airframe 0).
    await user.click(screen.getByRole('button', { name: 'Attitude' }));
    await user.click(within(screen.getByRole('group', { name: 'Demo airframe preview' })).getByRole('button', { name: 'AK Q5 Mk1' }));
    await waitFor(() => {
      expect(document.querySelector('.viewport-model')).toHaveTextContent('Quad X');
    });
    expect(screen.getByRole('button', { name: 'AK Q5 Mk1' })).toHaveAttribute('aria-pressed', 'true');
  }, 20000);

  it('locks the Demo airframe switcher while the Demo board is armed', async () => {
    const user = userEvent.setup();
    const board = makeBoard();
    const transport = new LinkTransport(new BoardLink(board));
    render(<App simulation={{ demo: () => transport }} />);

    await user.click(screen.getByRole('button', { name: 'Open demo' }));
    const switcher = await screen.findByRole('group', { name: 'Demo airframe preview' });
    await waitFor(() => {
      expect(within(switcher).getByRole('button', { name: 'AK Q5 Mk1' })).not.toBeDisabled();
    });

    board.setArmed(true);
    await waitFor(() => {
      expect(within(switcher).getByRole('button', { name: 'AK W2 Mk1' })).toBeDisabled();
    }, { timeout: 5000 });
    expect(within(switcher).getByRole('button', { name: 'AK Q5 Mk1' })).toHaveAttribute('aria-pressed', 'true');
    expect(within(switcher).getByRole('button', { name: 'AK W1 Mk1' })).toBeDisabled();
    expect(within(switcher).getByRole('button', { name: 'AK W2 Mk1' }).getAttribute('title')).toMatch(/armed/i);
    expect(document.querySelector('.topbar .armed')).toHaveClass('is-armed');
  }, 20000);

  it('hides the Demo airframe switcher on real AerialKit boards', async () => {
    const user = userEvent.setup();
    const realBoard = makeBoard({ product: 'aerialkit-f405' });
    const transport = new LinkTransport(new BoardLink(realBoard));
    render(<App simulation={{ bridge: () => transport }} />);

    await user.selectOptions(screen.getByRole('combobox', { name: 'Connection' }), 'bridge');
    await user.click(screen.getByRole('button', { name: 'Connect' }));

    expect(await screen.findByText('aerialkit-f405')).toBeInTheDocument();
    expect(document.querySelector('.viewport-model')).toHaveTextContent('Quad X');
    expect(screen.queryByRole('group', { name: 'Demo airframe preview' })).toBeNull();
    expect(screen.queryByRole('button', { name: 'AK W2 Mk1' })).toBeNull();
    expect(screen.queryByRole('button', { name: 'AK W1 Mk1' })).toBeNull();
  }, 20000);

  it('hides the Demo airframe switcher on foreign (MSP) and MAVLink boards', async () => {
    const mspTransport = new FixtureTransport('betaflight');
    const mspBoard = new MspBoard(mspTransport);
    await mspBoard.open();
    const { unmount: unmountMsp } = render(<ForeignWorkspace board={mspBoard} />);
    expect(screen.queryByRole('group', { name: 'Demo airframe preview' })).toBeNull();
    expect(screen.queryByRole('button', { name: 'AK Q5 Mk1' })).toBeNull();
    unmountMsp();
    await mspBoard.close();

    const mavTransport = new MavFixtureTransport();
    const mavBoard = new MavBoard(mavTransport);
    await mavBoard.open();
    const { unmount: unmountMav } = render(<MavWorkspace board={mavBoard} />);
    expect(screen.queryByRole('group', { name: 'Demo airframe preview' })).toBeNull();
    expect(screen.queryByRole('button', { name: 'AK Q5 Mk1' })).toBeNull();
    unmountMav();
    await mavBoard.close();
  });
});
