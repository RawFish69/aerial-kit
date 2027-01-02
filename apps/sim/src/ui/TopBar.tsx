import { VEHICLE_LIST, type VehicleId } from '../airframes/specs';
import type { CameraMode } from '../render/SimViewport';

export type AppMode = 'autopilot' | 'manual' | 'planner';

interface Props {
  vehicleId: VehicleId;
  onSelectVehicle: (id: VehicleId) => void;
  appMode: AppMode;
  onSelectAppMode: (mode: AppMode) => void;
  cameraMode: CameraMode;
  onSelectCamera: (mode: CameraMode) => void;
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
  appMode,
  onSelectAppMode,
  cameraMode,
  onSelectCamera,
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

      <div className="pill-group" role="group" aria-label="Experience mode">
        <button
          className={`sim-btn ${appMode === 'autopilot' ? 'active' : ''}`}
          onClick={() => onSelectAppMode('autopilot')}
        >
          Autopilot
        </button>
        <button
          className={`sim-btn ${appMode === 'manual' ? 'accent-solid' : ''}`}
          onClick={() => onSelectAppMode('manual')}
        >
          Fly Manual
        </button>
        <button
          className={`sim-btn ${appMode === 'planner' ? 'active' : ''}`}
          onClick={() => onSelectAppMode('planner')}
        >
          Path Planner
        </button>
      </div>

      <div className="pill-group" role="group" aria-label="Camera mode">
        {(
          [
            ['follow', 'Follow'],
            ['fpv', 'FPV'],
            ['free', 'Free'],
            ['map', 'Map'],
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
        <button className="sim-btn" onClick={onReset} title="Reset / Re-launch (R)">
          Reset
        </button>
        <button
          className={`sim-btn ${showXRay ? 'active' : ''}`}
          onClick={onToggleXRay}
          title="3D Physics Force Vectors (X)"
        >
          X-Ray
        </button>
        <button
          className={`sim-btn ${audioEnabled ? 'active' : ''}`}
          onClick={onToggleAudio}
          title="Toggle synthesized prop & wind audio"
        >
          {audioEnabled ? 'Sound On' : 'Sound'}
        </button>
        <button className="sim-btn" onClick={onShareLink} title="Copy shareable URL">
          Share
        </button>
        <button className="sim-btn" onClick={onToggleTheme} title="Toggle dark/light UI">
          {darkMode ? 'Light' : 'Dark'}
        </button>
        <button
          className={`sim-btn ${drawerOpen ? 'active' : ''}`}
          onClick={onToggleDrawer}
          title="Open Controller Tuner & Sandbox Drawer"
        >
          {drawerOpen ? 'Close Tuner' : 'Tuner'}
        </button>
      </div>
    </header>
  );
}
