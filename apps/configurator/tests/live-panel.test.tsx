import { render, screen } from '@testing-library/react';
import { expect, it } from 'vitest';

import { LivePanel } from '../src/ui/panels';

it('shows the position in degrees, not divided by 1e7 a second time', () => {
  // parseStatus already turns the wire's 1e-7 degrees into degrees; the panel
  // divided again until 2026-10-06 and showed 52.12 as 0.000005.
  const status = {
    flightState: 0,
    linkLive: 1,
    gpsFixType: 3,
    gpsSatellites: 12,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 0,
    lat: 52.1234567,
    lon: 4.9876543,
    motors: [0, 0, 0, 0],
  };
  render(
    <LivePanel
      live={{ status, telemetry: null, armed: 'disarmed', lastSeenMs: 0, stale: false } as never}
      telemetry={{ agreedHz: null, received: 0, lastFrameMs: null }}
    />,
  );
  expect(screen.getByText('52.1234567, 4.9876543')).toBeInTheDocument();
});
