import { useState } from 'react';
import type { AirframeSpec } from '../airframes/specs';
import { TUNING_PRESETS } from '../controllers/registry';
import type { ControllerId, FlightController, GainValues, StickInput } from '../controllers/types';
import type { GamepadConfig } from '../input/gamepad';
import type { RealismConfig } from '../physics/types';
import { PRESET_MISSIONS } from '../planner/presets';
import type { MissionPlan } from '../planner/types';
import type { EditTool } from '../render/SimViewport';
import { WORLD_ZONES, type WorldLandmarkZone } from '../render/terrain';
import { MiniScope, type ScopePoint } from './MiniScope';

type DrawerTab = 'tuner' | 'planner' | 'sandbox' | 'controls';

interface Props {
  spec: AirframeSpec;
  controller: FlightController;
  gains: GainValues;
  onChangeGain: (key: string, value: number) => void;
  onResetGains: () => void;
  onApplyPreset: (controllerId: ControllerId, overrides: Partial<GainValues>) => void;
  showControllerDebug: boolean;
  onToggleControllerDebug: () => void;
  showGhost: boolean;
  ghostLabel: string | null;
  onToggleGhost: () => void;
  onSaveGhostNow: () => void;
  onClearGhost: () => void;
  onRunBenchmark: () => void;
  scopeSamples: readonly ScopePoint[];

  mission: MissionPlan;
  selectedWaypointId: string | null;
  editTool: EditTool;
  onSelectEditTool: (tool: EditTool) => void;
  onSelectPresetMission: (missionId: string) => void;
  onJumpToZone: (zone: WorldLandmarkZone) => void;
  onUpdateMission: (updater: (prev: MissionPlan) => MissionPlan) => void;
  onEnterMapView: () => void;

  realism: RealismConfig;
  onChangeRealism: (patch: Partial<RealismConfig>) => void;
  onResetRealism: () => void;
  onDisturbKick: () => void;
  onDisturbFlip: () => void;
  simSpeed: number;
  paused: boolean;
  onChangeSimSpeed: (speed: number) => void;
  onTogglePause: () => void;

  gamepadConfig: GamepadConfig;
  onChangeGamepadConfig: (patch: Partial<GamepadConfig>) => void;
  gamepadName: string | null;
  liveSticks: StickInput;
}

export function ControlDrawer({
  spec,
  controller,
  gains,
  onChangeGain,
  onResetGains,
  onApplyPreset,
  showControllerDebug,
  onToggleControllerDebug,
  showGhost,
  ghostLabel,
  onToggleGhost,
  onSaveGhostNow,
  onClearGhost,
  onRunBenchmark,
  scopeSamples,
  mission,
  selectedWaypointId,
  editTool,
  onSelectEditTool,
  onSelectPresetMission,
  onJumpToZone,
  onUpdateMission,
  onEnterMapView,
  realism,
  onChangeRealism,
  onResetRealism,
  onDisturbKick,
  onDisturbFlip,
  simSpeed,
  paused,
  onChangeSimSpeed,
  onTogglePause,
  gamepadConfig,
  onChangeGamepadConfig,
  gamepadName,
  liveSticks,
}: Props) {
  const [tab, setTab] = useState<DrawerTab>('tuner');
  const selectedWp = mission.waypoints.find((w) => w.id === selectedWaypointId) ?? null;

  const relevantPresets = TUNING_PRESETS.filter((p) =>
    spec.kind === 'multirotor'
      ? p.controllerId.startsWith('quad_')
      : p.controllerId.startsWith('wing_'),
  );

  return (
    <aside className="drawer">
      <div className="drawer-tabs">
        {(
          [
            ['tuner', 'Tuner'],
            ['planner', 'Map / Plan'],
            ['sandbox', 'Sandbox'],
            ['controls', 'Controls'],
          ] as const
        ).map(([id, label]) => (
          <button
            key={id}
            className={`drawer-tab ${tab === id ? 'active' : ''}`}
            onClick={() => setTab(id)}
          >
            {label}
          </button>
        ))}
      </div>

      <div className="drawer-body">
        {tab === 'tuner' && (
          <>
            <div className="section-card">
              <div className="section-title">
                <span>Live Telemetry Scope</span>
              </div>
              <MiniScope samples={scopeSamples} />
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>1-Click Tuning Presets</span>
              </div>
              <div className="chip-grid">
                {relevantPresets.map((p) => (
                  <button
                    key={p.id}
                    className="sim-btn sm"
                    title={p.description}
                    onClick={() => onApplyPreset(p.controllerId, p.gains)}
                  >
                    {p.label}
                  </button>
                ))}
              </div>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>{controller.shortName} Gains</span>
                <button className="sim-btn sm" onClick={onResetGains}>
                  Defaults
                </button>
              </div>
              <div className="slider-desc">{controller.summary}</div>

              {controller.gains.map((def) => {
                const val = gains[def.key] ?? def.defaultValue;
                if (def.type === 'toggle') {
                  return (
                    <label key={def.key} className="toggle-row">
                      <span>{def.label}</span>
                      <input
                        type="checkbox"
                        checked={val >= 0.5}
                        onChange={(e) => onChangeGain(def.key, e.target.checked ? 1 : 0)}
                      />
                    </label>
                  );
                }
                return (
                  <div key={def.key} className="slider-row">
                    <div className="slider-head">
                      <span>{def.label}</span>
                      <span className="slider-val">
                        {val.toFixed(def.step < 0.1 ? 2 : def.step < 1 ? 1 : 0)}
                        {def.unit ? ` ${def.unit}` : ''}
                      </span>
                    </div>
                    <input
                      type="range"
                      min={def.min}
                      max={def.max}
                      step={def.step}
                      value={val}
                      onChange={(e) => onChangeGain(def.key, parseFloat(e.target.value))}
                    />
                  </div>
                );
              })}

              <label className="toggle-row" style={{ marginTop: 4 }}>
                <span>3D Controller Overlay</span>
                <input
                  type="checkbox"
                  checked={showControllerDebug}
                  onChange={onToggleControllerDebug}
                />
              </label>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Benchmark &amp; Ghost</span>
              </div>
              <div className="btn-row">
                <button className="sim-btn sm accent-solid" onClick={onRunBenchmark}>
                  Benchmark All
                </button>
                <button className="sim-btn sm" onClick={onSaveGhostNow}>
                  Save Ghost
                </button>
                {ghostLabel && (
                  <>
                    <button
                      className={`sim-btn sm ${showGhost ? 'active' : ''}`}
                      onClick={onToggleGhost}
                    >
                      {showGhost ? 'Hide Ghost' : 'Show Ghost'}
                    </button>
                    <button className="sim-btn sm danger" onClick={onClearGhost}>
                      Clear
                    </button>
                  </>
                )}
              </div>
            </div>
          </>
        )}

        {tab === 'planner' && (
          <>
            <div className="section-card">
              <div className="section-title">
                <span>600 m Open-World Zones</span>
                <button className="sim-btn sm" onClick={onEnterMapView}>
                  Map View
                </button>
              </div>
              <div className="chip-grid">
                {WORLD_ZONES.map((z) => (
                  <button key={z.id} className="sim-btn sm" onClick={() => onJumpToZone(z)}>
                    {z.label}
                  </button>
                ))}
              </div>
              <div className="slider-desc">
                Right-click anywhere on the terrain (hangars, obstacle yard, lake, or mountain ridge) to drop a beacon and route around all obstacles!
              </div>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Preset Courses</span>
              </div>
              <select
                className="sim-select"
                value={mission.id}
                onChange={(e) => onSelectPresetMission(e.target.value)}
              >
                {PRESET_MISSIONS.map((m) => (
                  <option key={m.id} value={m.id}>
                    {m.name}
                  </option>
                ))}
              </select>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Path &amp; Obstacle Tools</span>
              </div>
              <div className="btn-row">
                <button
                  className={`sim-btn sm ${editTool === 'fly_to' ? 'ok-solid' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'fly_to' ? 'none' : 'fly_to')}
                >
                  Click: Fly Here
                </button>
                <button
                  className={`sim-btn sm ${editTool === 'add_waypoint' ? 'active' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'add_waypoint' ? 'none' : 'add_waypoint')}
                >
                  + Waypoint
                </button>
                <button
                  className={`sim-btn sm ${editTool === 'drag_waypoint' ? 'active' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'drag_waypoint' ? 'none' : 'drag_waypoint')}
                >
                  Drag WPs
                </button>
                <button
                  className={`sim-btn sm ${editTool === 'add_obstacle' ? 'active' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'add_obstacle' ? 'none' : 'add_obstacle')}
                >
                  + Drop Pylon
                </button>
              </div>
              <div className="btn-row">
                <button
                  className="sim-btn sm"
                  onClick={() =>
                    onUpdateMission((m) => ({
                      ...m,
                      waypoints: m.waypoints.length > 2 ? m.waypoints.slice(0, -1) : m.waypoints,
                    }))
                  }
                >
                  Undo WP
                </button>
                <button
                  className="sim-btn sm danger"
                  onClick={() => onUpdateMission((m) => ({ ...m, obstacles: [] }))}
                >
                  Clear Pylons ({mission.obstacles.length})
                </button>
              </div>

              {selectedWp && (
                <div className="slider-row" style={{ paddingTop: 4, borderTop: '1px solid var(--border)' }}>
                  <div className="slider-head">
                    <span>Selected WP Altitude</span>
                    <span className="slider-val">{selectedWp.position[2].toFixed(1)} m</span>
                  </div>
                  <input
                    type="range"
                    min={3}
                    max={85}
                    step={0.5}
                    value={selectedWp.position[2]}
                    onChange={(e) => {
                      const z = parseFloat(e.target.value);
                      onUpdateMission((m) => ({
                        ...m,
                        waypoints: m.waypoints.map((w) =>
                          w.id === selectedWp.id
                            ? { ...w, position: [w.position[0], w.position[1], z] }
                            : w,
                        ),
                      }));
                    }}
                  />
                </div>
              )}
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>A* &amp; Minimum-Snap</span>
              </div>
              <label className="toggle-row">
                <span>Closed Loop Circuit</span>
                <input
                  type="checkbox"
                  checked={mission.closedLoop}
                  onChange={(e) =>
                    onUpdateMission((m) => ({ ...m, closedLoop: e.target.checked }))
                  }
                />
              </label>
              <label className="toggle-row">
                <span>A* Obstacle &amp; Terrain Avoidance</span>
                <input
                  type="checkbox"
                  checked={mission.useAStar}
                  onChange={(e) => onUpdateMission((m) => ({ ...m, useAStar: e.target.checked }))}
                />
              </label>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Cruise Max Speed</span>
                  <span className="slider-val">{mission.vMax.toFixed(1)} m/s</span>
                </div>
                <input
                  type="range"
                  min={4}
                  max={25}
                  step={0.5}
                  value={mission.vMax}
                  onChange={(e) =>
                    onUpdateMission((m) => ({ ...m, vMax: parseFloat(e.target.value) }))
                  }
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Max Acceleration</span>
                  <span className="slider-val">{mission.aMax.toFixed(1)} m/s²</span>
                </div>
                <input
                  type="range"
                  min={4}
                  max={22}
                  step={0.5}
                  value={mission.aMax}
                  onChange={(e) =>
                    onUpdateMission((m) => ({ ...m, aMax: parseFloat(e.target.value) }))
                  }
                />
              </div>
            </div>
          </>
        )}

        {tab === 'sandbox' && (
          <>
            <div className="section-card">
              <div className="section-title">
                <span>Disturbance Tests</span>
              </div>
              <div className="btn-row">
                <button className="sim-btn sm accent-solid" onClick={onDisturbFlip}>
                  {spec.kind === 'multirotor' ? 'Tip 130° Recovery' : 'Roll 75° Upset'}
                </button>
                <button className="sim-btn sm" onClick={onDisturbKick}>
                  Mid-Air Gust Kick
                </button>
              </div>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Wind &amp; Hardware Realism</span>
                <button className="sim-btn sm" onClick={onResetRealism}>
                  Calm
                </button>
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Steady Wind</span>
                  <span className="slider-val">{realism.windSpeedMps.toFixed(1)} m/s</span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={12}
                  step={0.5}
                  value={realism.windSpeedMps}
                  onChange={(e) => onChangeRealism({ windSpeedMps: parseFloat(e.target.value) })}
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Wind Direction</span>
                  <span className="slider-val">{Math.round(realism.windDirDeg)}°</span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={360}
                  step={10}
                  value={realism.windDirDeg}
                  onChange={(e) => onChangeRealism({ windDirDeg: parseFloat(e.target.value) })}
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Turbulence Gusts</span>
                  <span className="slider-val">{realism.gustIntensityMps.toFixed(1)} m/s</span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={6}
                  step={0.2}
                  value={realism.gustIntensityMps}
                  onChange={(e) => onChangeRealism({ gustIntensityMps: parseFloat(e.target.value) })}
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Motor Lag Scale</span>
                  <span className="slider-val">{realism.motorLagScale.toFixed(1)}×</span>
                </div>
                <input
                  type="range"
                  min={0.5}
                  max={4.0}
                  step={0.1}
                  value={realism.motorLagScale}
                  onChange={(e) => onChangeRealism({ motorLagScale: parseFloat(e.target.value) })}
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>IMU Latency</span>
                  <span className="slider-val">{Math.round(realism.imuDelayMs)} ms</span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={40}
                  step={2}
                  value={realism.imuDelayMs}
                  onChange={(e) => onChangeRealism({ imuDelayMs: parseFloat(e.target.value) })}
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Motor Power-Loss Fault</span>
                </div>
                <select
                  className="sim-select"
                  value={realism.failedMotorIndex}
                  onChange={(e) =>
                    onChangeRealism({ failedMotorIndex: parseInt(e.target.value, 10) })
                  }
                >
                  <option value={-1}>All Motors Healthy</option>
                  {spec.kind === 'multirotor' ? (
                    <>
                      <option value={0}>Motor 1 (Rear Right) — 35%</option>
                      <option value={1}>Motor 2 (Front Right) — 35%</option>
                      <option value={2}>Motor 3 (Rear Left) — 35%</option>
                      <option value={3}>Motor 4 (Front Left) — 35%</option>
                    </>
                  ) : spec.id === 'ak_w2_mk1' ? (
                    <>
                      <option value={0}>Left Pusher — 25%</option>
                      <option value={1}>Right Pusher — 25%</option>
                    </>
                  ) : (
                    <option value={0}>Main Pusher — 25%</option>
                  )}
                </select>
              </div>
              {spec.id === 'ak_w1_mk1' && (
                <>
                  <label className="toggle-row">
                    <span>Motor Reaction Torque Roll</span>
                    <input
                      type="checkbox"
                      checked={realism.enableTorqueRoll}
                      onChange={(e) => onChangeRealism({ enableTorqueRoll: e.target.checked })}
                    />
                  </label>
                  <label className="toggle-row">
                    <span>Prop-Wash Elevon Authority</span>
                    <input
                      type="checkbox"
                      checked={realism.enablePropWash}
                      onChange={(e) => onChangeRealism({ enablePropWash: e.target.checked })}
                    />
                  </label>
                </>
              )}
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Time Scale</span>
              </div>
              <div className="pill-group" style={{ width: '100%' }}>
                {[0.25, 0.5, 1.0].map((spd) => (
                  <button
                    key={spd}
                    style={{ flex: 1, justifyContent: 'center' }}
                    className={`sim-btn sm ${!paused && simSpeed === spd ? 'active' : ''}`}
                    onClick={() => onChangeSimSpeed(spd)}
                  >
                    {spd}×
                  </button>
                ))}
                <button
                  style={{ flex: 1, justifyContent: 'center' }}
                  className={`sim-btn sm ${paused ? 'active' : ''}`}
                  onClick={onTogglePause}
                >
                  {paused ? 'Resume' : 'Pause'}
                </button>
              </div>
            </div>
          </>
        )}

        {tab === 'controls' && (
          <>
            <div className="section-card">
              <div className="section-title">
                <span>Keyboard &amp; Mouse</span>
              </div>
              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 6, fontSize: 11.5 }}>
                <div><span className="kbd">W</span>/<span className="kbd">S</span> Throttle</div>
                <div><span className="kbd">↑</span>/<span className="kbd">↓</span> Pitch</div>
                <div><span className="kbd">A</span>/<span className="kbd">D</span> Yaw</div>
                <div><span className="kbd">←</span>/<span className="kbd">→</span> Roll</div>
                <div><span className="kbd">R-Click</span> Fly Here (A*)</div>
                <div><span className="kbd">L-Drag</span> Orbit Cam</div>
                <div><span className="kbd">P</span> Manual / Auto</div>
                <div><span className="kbd">R</span> Reset</div>
                <div><span className="kbd">C</span> Cycle Camera</div>
                <div><span className="kbd">1</span><span className="kbd">2</span><span className="kbd">3</span> Vehicle</div>
              </div>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>USB RC Transmitter / Gamepad</span>
                <span style={{ color: gamepadName ? 'var(--ok)' : 'var(--ink-faint)' }}>
                  {gamepadName ? 'Connected' : 'None'}
                </span>
              </div>
              <div className="slider-desc">
                {gamepadName
                  ? `Active: ${gamepadName}`
                  : 'Plug in an EdgeTX/ELRS USB HID radio or Xbox/PS controller and move any stick.'}
              </div>

              {(
                [
                  ['Roll', (liveSticks.roll + 1) * 50],
                  ['Pitch', (liveSticks.pitch + 1) * 50],
                  ['Yaw', (liveSticks.yaw + 1) * 50],
                  ['Throttle', liveSticks.throttle * 100],
                ] as const
              ).map(([label, pct]) => (
                <div key={label} style={{ display: 'flex', alignItems: 'center', gap: 8, fontSize: 11.5 }}>
                  <span style={{ width: 56, color: 'var(--ink-soft)' }}>{label}</span>
                  <div className="stick-bar-track" style={{ flex: 1 }}>
                    <div className="stick-bar-fill" style={{ width: `${Math.max(0, Math.min(100, pct))}%` }} />
                  </div>
                </div>
              ))}

              <div className="pill-group" style={{ width: '100%', marginTop: 4 }}>
                <button
                  style={{ flex: 1, justifyContent: 'center' }}
                  className={`sim-btn sm ${gamepadConfig.mode === 'mode2' ? 'active' : ''}`}
                  onClick={() => onChangeGamepadConfig({ mode: 'mode2' })}
                >
                  Mode 2
                </button>
                <button
                  style={{ flex: 1, justifyContent: 'center' }}
                  className={`sim-btn sm ${gamepadConfig.mode === 'mode1' ? 'active' : ''}`}
                  onClick={() => onChangeGamepadConfig({ mode: 'mode1' })}
                >
                  Mode 1
                </button>
              </div>

              <label className="toggle-row">
                <span>RC Full-Range Throttle (-1..+1)</span>
                <input
                  type="checkbox"
                  checked={gamepadConfig.rcThrottleFullRange}
                  onChange={(e) => onChangeGamepadConfig({ rcThrottleFullRange: e.target.checked })}
                />
              </label>
              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 6 }}>
                <label className="toggle-row">
                  <span>Invert Roll</span>
                  <input
                    type="checkbox"
                    checked={gamepadConfig.invertRoll}
                    onChange={(e) => onChangeGamepadConfig({ invertRoll: e.target.checked })}
                  />
                </label>
                <label className="toggle-row">
                  <span>Invert Pitch</span>
                  <input
                    type="checkbox"
                    checked={gamepadConfig.invertPitch}
                    onChange={(e) => onChangeGamepadConfig({ invertPitch: e.target.checked })}
                  />
                </label>
                <label className="toggle-row">
                  <span>Invert Yaw</span>
                  <input
                    type="checkbox"
                    checked={gamepadConfig.invertYaw}
                    onChange={(e) => onChangeGamepadConfig({ invertYaw: e.target.checked })}
                  />
                </label>
                <label className="toggle-row">
                  <span>Invert Thr</span>
                  <input
                    type="checkbox"
                    checked={gamepadConfig.invertThrottle}
                    onChange={(e) => onChangeGamepadConfig({ invertThrottle: e.target.checked })}
                  />
                </label>
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Deadzone</span>
                  <span className="slider-val">{(gamepadConfig.deadzone * 100).toFixed(0)}%</span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={0.2}
                  step={0.01}
                  value={gamepadConfig.deadzone}
                  onChange={(e) => onChangeGamepadConfig({ deadzone: parseFloat(e.target.value) })}
                />
              </div>
            </div>
          </>
        )}
      </div>
    </aside>
  );
}
