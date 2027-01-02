import { VEHICLE_LIST, type VehicleId } from '../airframes/specs';
import type { ControllerId, FlightController } from '../controllers/types';
import type { CameraMode } from '../render/SimViewport';

interface Props {
  vehicleId: VehicleId;
  onSelectVehicle: (id: VehicleId) => void;
  controllers: readonly FlightController[];
  controllerId: ControllerId;
  onSelectController: (id: ControllerId) => void;
  cameraMode: CameraMode;
  onSelectCamera: (mode: CameraMode) => void;
  isManual: boolean;
  onTogglePilotAutopilot: () => void;
  onReset: () => void;
  showXRay: boolean;
  onToggleXRay: () => void;
  audioEnabled: boolean;
  onToggleAudio: () => void;
  onShareLink: () => void;
  darkMode: boolean;
  onToggleTheme: () => void;
  drawerOpen: boolean;
  onToggleDrawer: () => void;
}

export function TopBar({
  vehicleId,
  onSelectVehicle,
  controllers,
  controllerId,
  onSelectController,
  cameraMode,
  onSelectCamera,
  isManual,
  onTogglePilotAutopilot,
  onReset,
  showXRay,
  onToggleXRay,
  audioEnabled,
  onToggleAudio,
  onShareLink,
  darkMode,
  onToggleTheme,
  drawerOpen,
  onToggleDrawer,
}: Props) {
  const baseUrl = import.meta.env.BASE_URL;
  // When hosted at /aerial-kit/sim/, '../' returns directly to the Configurator portal at /aerial-kit/
  const configuratorHref = baseUrl.endsWith('/sim/') ? '../' : 'https://rawfish69.github.io/aerial-kit/';
  const logoSrc = `${baseUrl}brand/${darkMode ? 'aerial-kit-mark-dark.svg' : 'aerial-kit-mark.svg'}`;

  return (
    <header className="topbar">
      <div className="topbar-brand">
        <img src={logoSrc} alt="Aerial Kit" />
        <span>AerialKit Sim</span>
        <a className="portal-link" href={configuratorHref} title="Back to Aerial Kit Configurator">
          ← Configurator
        </a>
      </div>

      <div className="topbar-group">
        <select
          className="sim-select"
          aria-label="Vehicle"
          value={vehicleId}
          onChange={(e) => onSelectVehicle(e.target.value as VehicleId)}
        >
          {VEHICLE_LIST.map((v) => (
            <option key={v.id} value={v.id}>
              {v.label} — {v.kind === 'multirotor' ? '5" Quad' : v.id === 'ak_w2_mk1' ? 'Twin Wing' : 'Single Wing'}
            </option>
          ))}
        </select>

        <select
          className="sim-select"
          aria-label="Flight controller"
          value={controllerId}
          onChange={(e) => onSelectController(e.target.value as ControllerId)}
        >
          {controllers.map((c) => (
            <option key={c.id} value={c.id}>
              {c.isManual ? '[Pilot] ' : '[Auto] '}
              {c.shortName}
            </option>
          ))}
        </select>

        <button
          className={`sim-btn ${isManual ? 'accent-solid' : 'active'}`}
          onClick={onTogglePilotAutopilot}
          title="Switch between Pilot Manual and Autopilot (P)"
        >
          {isManual ? 'Autopilot (P)' : 'Take Control (P)'}
        </button>
      </div>

      <div className="pill-group" role="group" aria-label="Camera mode">
        {(
          [
            ['chase', 'Chase'],
            ['fpv', 'FPV'],
            ['orbit', 'Orbit'],
            ['plan', 'Plan'],
          ] as const
        ).map(([id, label]) => (
          <button
            key={id}
            className={`sim-btn ${cameraMode === id ? 'active' : ''}`}
            onClick={() => onSelectCamera(id)}
          >
            {label}
          </button>
        ))}
      </div>

      <div className="topbar-spacer" />

      <div className="topbar-group">
        <button className="sim-btn" onClick={onReset} title="Reset / Hand-Launch (R)">
          Reset
        </button>
        <button
          className={`sim-btn ${showXRay ? 'active' : ''}`}
          onClick={onToggleXRay}
          title="Toggle 3D physics force vectors (X-Ray Mode)"
        >
          X-Ray
        </button>
        <button
          className={`sim-btn ${audioEnabled ? 'active' : ''}`}
          onClick={onToggleAudio}
          title="Toggle synthesized prop & wind audio"
        >
          {audioEnabled ? 'Audio On' : 'Audio Off'}
        </button>
        <button className="sim-btn" onClick={onShareLink} title="Copy shareable link with course & tuning">
          Share
        </button>
        <button className="sim-btn" onClick={onToggleTheme} title="Toggle dark/light theme">
          {darkMode ? 'Light' : 'Dark'}
        </button>
        <button
          className={`sim-btn ${drawerOpen ? 'active' : ''}`}
          onClick={onToggleDrawer}
          title="Toggle Tuning & Path Planner drawer"
        >
          {drawerOpen ? 'Hide Panel' : 'Tuner / Plan'}
        </button>
      </div>
    </header>
  );
}
