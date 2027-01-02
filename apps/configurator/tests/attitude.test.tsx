import { render, screen } from '@testing-library/react';
import { describe, expect, it, vi } from 'vitest';
import type { Status } from '../src/protocol/messages';
import type { LiveView } from '../src/session/types';
import { AttitudeView, fallbackModelLabel, viewportThemePalette } from '../src/ui/views/Attitude';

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
});
