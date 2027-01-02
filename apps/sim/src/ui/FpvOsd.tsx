import type { AirframeSpec } from '../airframes/specs';
import type { ControllerId, FlightController, StickInput } from '../controllers/types';
import { hudAngles, RAD2DEG } from '../math/vec3';
import type { SimState } from '../physics/types';
import type { CameraMode, EditTool } from '../render/SimViewport';

interface Props {
  state: SimState;
  spec: AirframeSpec;
  cameraMode: CameraMode;
  controllers: readonly FlightController[];
  activeController: FlightController;
  onSelectController: (id: ControllerId) => void;
  editTool: EditTool;
  onToggleFlyToTool: () => void;
  onDisturbFlip: () => void;
  onRunBenchmark: () => void;
  onSaveGhost: () => void;
  onOpenTuner: () => void;
  trackErrorM: number;
  aglM: number;
  solveMs: number;
  lapTimeS: number;
  bestLapS: number | null;
  gatesPassed: number;
  totalGates: number;
  gamepadName: string | null;
  ghostLabel: string | null;
  liveSticks: StickInput;
  onReset: () => void;
}

export function FpvOsd({
  state,
  spec,
  cameraMode,
  controllers,
  activeController,
  onSelectController,
  editTool,
  onToggleFlyToTool,
  onDisturbFlip,
  onRunBenchmark,
  onSaveGhost,
  onOpenTuner,
  trackErrorM,
  aglM,
  solveMs,
  lapTimeS,
  bestLapS,
  gatesPassed,
  totalGates,
  gamepadName,
  ghostLabel,
  liveSticks,
  onReset,
}: Props) {
  const { roll, pitch, yaw } = hudAngles(state.quat, spec.frame);
  const rollDeg = roll * RAD2DEG;
  const pitchDeg = pitch * RAD2DEG;
  const headingDeg = (((90 - yaw * RAD2DEG) % 360) + 360) % 360;
  const aoaDeg = state.alphaRad * RAD2DEG;
  const avgThrottlePct = Math.round(
    (state.motorOutputs.reduce((a, b) => a + b, 0) / Math.max(1, state.motorOutputs.length)) * 100,
  );

  const isManual = activeController.isManual;
  const visibleControllers = controllers.filter((c) => c.isManual === isManual);

  return (
    <div className="hud-layer">
      {/* FPV cockpit horizon reticle */}
      {cameraMode === 'fpv' && (
        <svg className="osd-svg" viewBox="0 0 1000 600" preserveAspectRatio="xMidYMid slice">
          <g transform={`translate(500 300) rotate(${(-rollDeg).toFixed(1)}) translate(0 ${(pitchDeg * 4.5).toFixed(1)})`}>
            <line x1={-130} y1={0} x2={-36} y2={0} stroke="rgba(255,255,255,0.78)" strokeWidth={2} />
            <line x1={36} y1={0} x2={130} y2={0} stroke="rgba(255,255,255,0.78)" strokeWidth={2} />
            {[-20, -10, 10, 20].map((deg) => (
              <g key={deg} transform={`translate(0 ${-deg * 4.5})`}>
                <line
                  x1={-55}
                  y1={0}
                  x2={-22}
                  y2={0}
                  stroke="rgba(255,255,255,0.48)"
                  strokeWidth={1.4}
                  strokeDasharray={deg < 0 ? '4 4' : undefined}
                />
                <line
                  x1={22}
                  y1={0}
                  x2={55}
                  y2={0}
                  stroke="rgba(255,255,255,0.48)"
                  strokeWidth={1.4}
                  strokeDasharray={deg < 0 ? '4 4' : undefined}
                />
              </g>
            ))}
          </g>
          <path
            d="M 484 300 L 494 300 L 500 306 L 506 300 L 516 300"
            fill="none"
            stroke="#fbbf24"
            strokeWidth={2.2}
          />
          <circle cx={500} cy={300} r={2} fill="#fbbf24" />
        </svg>
      )}

      {/* Subtle interaction hint in top-left */}
      {cameraMode !== 'fpv' && (
        <div className="camera-hint">
          Drag: Orbit · Scroll: Zoom · <strong>Right-Click anywhere: Fly Here (A*)</strong> · Dbl-Click: Recenter
        </div>
      )}

      {/* Crash / Stall warnings */}
      {state.crashed && (
        <div className="alert-banner" style={{ pointerEvents: 'auto', display: 'flex', gap: 10, alignItems: 'center' }}>
          <span>IMPACT DETECTED</span>
          <button className="sim-btn sm" onClick={onReset} style={{ background: '#fff', color: '#b91c1c' }}>
            Reset (R)
          </button>
        </div>
      )}
      {!state.crashed && state.stalled && (
        <div className="alert-banner">STALL WARNING — LOWER NOSE / ADD THROTTLE</div>
      )}

      {/* Live dual-stick feedback overlay in Manual Fly mode */}
      {isManual && (
        <div className="sticks-overlay">
          <div className="stick-pad">
            <div className="stick-cross-h" />
            <div className="stick-cross-v" />
            <div
              className="stick-dot"
              style={{
                left: `${50 + liveSticks.yaw * 38}%`,
                top: `${88 - liveSticks.throttle * 76}%`,
              }}
            />
            <div className="stick-caption">THR / YAW (WASD)</div>
          </div>
          <div className="stick-pad">
            <div className="stick-cross-h" />
            <div className="stick-cross-v" />
            <div
              className="stick-dot"
              style={{
                left: `${50 + liveSticks.roll * 38}%`,
                top: `${50 - liveSticks.pitch * 38}%`,
              }}
            />
            <div className="stick-caption">PITCH / ROLL (Arrows)</div>
          </div>
        </div>
      )}

      {/* Floating Bottom-Left 1-Click Controller & Action Dock */}
      <div className="floating-dock">
        <div className="dock-row">
          <span className="dock-label">{isManual ? 'Pilot Mode' : 'Controller'}</span>
          {visibleControllers.map((c) => (
            <button
              key={c.id}
              className={`sim-btn sm ${c.id === activeController.id ? 'active' : ''}`}
              title={c.summary}
              onClick={() => onSelectController(c.id)}
            >
              {c.shortName}
            </button>
          ))}
          <button
            className={`sim-btn sm ${editTool === 'fly_to' ? 'ok-solid' : ''}`}
            onClick={onToggleFlyToTool}
            title="Click anywhere on the 600m map to route there avoiding all obstacles"
          >
            {editTool === 'fly_to' ? 'Click Map Target…' : 'Fly To Point'}
          </button>
          <button
            className="sim-btn sm"
            onClick={onDisturbFlip}
            title="Apply a sudden roll disturbance to test controller recovery"
          >
            {spec.kind === 'multirotor' ? 'Tip 130°' : 'Upset 75°'}
          </button>
          <button className="sim-btn sm" onClick={onRunBenchmark} title="Benchmark all controllers on this path">
            Benchmark
          </button>
          <button className="sim-btn sm" onClick={onSaveGhost} title="Save current flight as translucent ghost">
            Save Ghost
          </button>
          <button className="sim-btn sm" onClick={onOpenTuner} title="Adjust controller gains & wind">
            Tune…
          </button>
        </div>
      </div>

      {/* Slim Bottom Telemetry Strip */}
      <div className="telemetry-bar">
        <div className="telem-item">
          <span className="telem-label">Mode</span>
          <span className={`telem-val ${isManual ? 'warn' : 'ok'}`}>{activeController.shortName}</span>
        </div>
        <div className="telem-item">
          <span className="telem-label">{spec.kind === 'fixed_wing' ? 'IAS' : 'SPD'}</span>
          <span className="telem-val">{state.airspeed.toFixed(1)} m/s</span>
        </div>
        <div className="telem-item">
          <span className="telem-label">AGL</span>
          <span className="telem-val">{aglM.toFixed(1)} m</span>
        </div>
        <div className="telem-item">
          <span className="telem-label">POS</span>
          <span className="telem-val">
            {Math.round(state.position[0])}, {Math.round(state.position[1])} m
          </span>
        </div>
        <div className="telem-item">
          <span className="telem-label">HDG</span>
          <span className="telem-val">{Math.round(headingDeg).toString().padStart(3, '0')}°</span>
        </div>
        <div className="telem-item">
          <span className="telem-label">THR</span>
          <span className="telem-val">{avgThrottlePct}%</span>
        </div>
        <div className="telem-item">
          <span className="telem-label">BAT</span>
          <span className={`telem-val ${state.batterySoc < 0.25 ? 'danger' : ''}`}>
            {state.batteryVoltage.toFixed(1)}V
          </span>
        </div>
        {spec.kind === 'fixed_wing' && (
          <div className="telem-item">
            <span className="telem-label">AoA</span>
            <span className={`telem-val ${state.stalled ? 'danger' : ''}`}>{aoaDeg.toFixed(1)}°</span>
          </div>
        )}
        {!isManual && (
          <div className="telem-item">
            <span className="telem-label">Err</span>
            <span className="telem-val">{trackErrorM.toFixed(2)} m</span>
          </div>
        )}
        <div className="telem-item">
          <span className="telem-label">Solve</span>
          <span className="telem-val">{solveMs.toFixed(2)} ms</span>
        </div>
        {totalGates > 0 && (
          <div className="telem-item">
            <span className="telem-label">Gates</span>
            <span className="telem-val">
              {gatesPassed}/{totalGates} · {lapTimeS.toFixed(1)}s
              {bestLapS !== null ? ` (Best ${bestLapS.toFixed(1)}s)` : ''}
            </span>
          </div>
        )}
        {ghostLabel && (
          <div className="telem-item">
            <span className="telem-label">Ghost</span>
            <span className="telem-val" style={{ color: '#22d3ee' }}>{ghostLabel}</span>
          </div>
        )}
        {gamepadName && (
          <div className="telem-item" style={{ marginLeft: 'auto' }}>
            <span className="telem-label">RC/Pad</span>
            <span className="telem-val ok">{gamepadName}</span>
          </div>
        )}
      </div>
    </div>
  );
}
