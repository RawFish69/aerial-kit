/**
 * The app with simulated devices, for looking at states that would otherwise
 * need a board: every flash outcome, the other firmware families, an armed
 * board and parameters this app has never seen.
 *
 * Served by `npm run dev` at /dev/sim.html. It is not an entry of the
 * production build, and nothing here opens a real port.
 *
 *   ?flash=ok|connect|chip|size|fail|reset|slow   what the fake ROM loader does
 *   &device=msp|inav|mavlink                      what "Local bridge" reaches
 *   &table=new                                    adds unknown parameters
 *
 * In the console, `sim.arm(true)` arms the demo board.
 */
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import '@blueprintjs/core/lib/css/blueprint.css';
import '../src/styles.css';
import type { Loader } from '../src/firmware/flash';
import { DemoTransport, demoParameters } from '../src/transport/demo';
import { App } from '../src/ui/App';
import { applyTheme, loadTheme } from '../src/ui/theme';
import { MavFixtureTransport } from '../tests/mavlink-link';
import { FixtureTransport } from '../tests/msp-link';

const query = new URLSearchParams(location.search);
const flashMode = query.get('flash') ?? 'ok';
const device = query.get('device') ?? 'msp';
const pause = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));

function loader(): Loader {
  return {
    async connect() {
      await pause(150);
      if (flashMode === 'connect') throw new Error('Failed to connect with the device (simulated)');
      return flashMode === 'chip' ? 'ESP32-C3' : 'ESP32-S3';
    },
    async flashBytes() {
      return (flashMode === 'size' ? 4 : 8) * 1024 * 1024;
    },
    async write(segments, progress) {
      for (const [i, segment] of segments.entries()) {
        for (let step = 1; step <= 10; step++) {
          await pause(60);
          progress(i, (segment.bytes.length * step) / 10, segment.bytes.length);
          if (step === 4 && flashMode === 'fail') throw new Error('serial port lost (simulated)');
          if (step === 4 && flashMode === 'slow') await new Promise(() => {});
        }
      }
    },
    async finish() {
      if (flashMode === 'reset') throw new Error('reset failed (simulated)');
    },
    async abort() {},
  };
}

/** Parameters a newer firmware might add: one with no group this app names, one with nothing but a value. */
const NEW_ROWS = [
  { name: 'wing_cruise_speed_mps', value: '18.0', default: '18.0', type: 'float' as const, decimals: 1, min: 5, max: 60,
    group: 99, help: 'Airspeed a fixed wing holds while returning, in metres per second.' },
  { name: 'dshot_mode', value: '2', group: 0 },
];

let demo: DemoTransport | null = null;
Object.assign(window, { sim: { arm: (on: boolean) => demo?.board.setArmed(on) } });

applyTheme(loadTheme());
createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <App
      simulation={{
        flashLoader: async () => loader(),
        demo: () => {
          demo = new DemoTransport(
            query.get('table') === 'new' ? { parameters: [...demoParameters(), ...NEW_ROWS] } : {},
          );
          return demo;
        },
        bridge: () => {
          if (device !== 'mavlink') return new FixtureTransport(device === 'inav' ? 'inav' : 'betaflight');
          // A vehicle talks without being asked, so the stand-in has to as well.
          const link = new MavFixtureTransport();
          setInterval(() => link.vehicle.stream.forEach((name) => link.vehicle.say(name)), 500);
          return link;
        },
      }}
    />
  </StrictMode>,
);
