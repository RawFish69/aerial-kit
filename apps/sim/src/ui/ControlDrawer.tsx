import { useState } from 'react';
import type { AirframeSpec } from '../airframes/specs';
import { TUNING_PRESETS } from '../controllers/registry';
import type { ControllerId, FlightController, GainValues, StickInput } from '../controllers/types';
import type { GamepadConfig } from '../input/gamepad';
import type { RealismConfig } from '../physics/types';
import { PRESET_MISSIONS } from '../planner/presets';
import type { MissionPlan } from '../planner/types';
import type { EditTool } from '../render/SimViewport';
import type { SceneId } from '../render/terrain';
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
  onSelectScene: (scene: SceneId) => void;
  onUpdateMission: (updater: (prev: MissionPlan) => MissionPlan) => void;
  onEnterPlanView: () => void;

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
  onSelectScene,
  onUpdateMission,
  onEnterPlanView,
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
            ['planner', 'Planner'],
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
                <span>{controller.name}</span>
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
                    {def.description && <div className="slider-desc">{def.description}</div>}
                  </div>
                );
              })}

              <label className="toggle-row" style={{ marginTop: 4 }}>
                <span>3D Controller Overlay (NMPC/MPPI/L1)</span>
                <input
                  type="checkbox"
                  checked={showControllerDebug}
                  onChange={onToggleControllerDebug}
                />
              </label>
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
                <span>Compare &amp; Ghost Race</span>
              </div>
              <div className="btn-row">
                <button className="sim-btn sm accent-solid" onClick={onRunBenchmark}>
                  Benchmark All Controllers
                </button>
                <button className="sim-btn sm" onClick={onSaveGhostNow}>
                  Save Current Run as Ghost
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
              <div className="slider-desc">
                {ghostLabel
                  ? `Active ghost: ${ghostLabel}. Switch controllers to race side-by-side!`
                  : 'Run any controller, save it as a ghost, then switch controllers or fly manual to race it.'}
              </div>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Live Telemetry Scope</span>
              </div>
              <MiniScope samples={scopeSamples} />
            </div>
          </>
        )}

        {tab === 'planner' && (
          <>
            <div className="section-card">
              <div className="section-title">
                <span>Scene &amp; Preset Course</span>
              </div>
              <div className="pill-group" style={{ width: '100%' }}>
                <button
                  style={{ flex: 1, justifyContent: 'center' }}
                  className={`sim-btn sm ${mission.scene === 'race_arena' ? 'active' : ''}`}
                  onClick={() => onSelectScene('race_arena')}
                >
                  Race Arena
                </button>
                <button
                  style={{ flex: 1, justifyContent: 'center' }}
                  className={`sim-btn sm ${mission.scene === 'alpine_valley' ? 'active' : ''}`}
                  onClick={() => onSelectScene('alpine_valley')}
                >
                  Alpine Valley
                </button>
              </div>
              <select
                className="sim-select"
                value={mission.id}
                onChange={(e) => onSelectPresetMission(e.target.value)}
              >
                {PRESET_MISSIONS.map((m) => (
                  <option key={m.id} value={m.id}>
                    {m.name} ({m.scene === 'alpine_valley' ? 'Alpine' : 'Arena'})
                  </option>
                ))}
              </select>
            </div>

            <div className="section-card">
              <div className="section-title">
                <span>Interactive 3D Path Editor</span>
                <button className="sim-btn sm" onClick={onEnterPlanView}>
                  Top-Down
                </button>
              </div>
              <div className="btn-row">
                <button
                  className={`sim-btn sm ${editTool === 'add_waypoint' ? 'active' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'add_waypoint' ? 'none' : 'add_waypoint')}
                >
                  + Add Waypoint
                </button>
                <button
                  className={`sim-btn sm ${editTool === 'drag_waypoint' ? 'active' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'drag_waypoint' ? 'none' : 'drag_waypoint')}
                >
                  Drag Waypoint
                </button>
                <button
                  className={`sim-btn sm ${editTool === 'add_obstacle' ? 'active' : ''}`}
                  onClick={() => onSelectEditTool(editTool === 'add_obstacle' ? 'none' : 'add_obstacle')}
                >
                  + Drop Pylon
                </button>
              </div>
              <div className="slider-desc">
                {editTool === 'add_waypoint'
                  ? 'Click anywhere in the 3D scene to append a waypoint (or drag existing spheres).'
                  : editTool === 'drag_waypoint'
                    ? 'Click and drag any blue/green waypoint sphere to reshape the live min-snap curve.'
                    : editTool === 'add_obstacle'
                      ? 'Click on the ground to drop a red pylon — watch A* reroute or MPPI dodge it!'
                      : 'Pick a tool above to edit waypoints & drop obstacles directly in 3D.'}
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
                  Undo Waypoint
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
                    min={1.5}
                    max={mission.scene === 'alpine_valley' ? 80 : 16}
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
                <span>Minimum-Snap &amp; A* Settings</span>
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
                <span>A* Obstacle Avoidance Routing</span>
                <input
                  type="checkbox"
                  checked={mission.useAStar}
                  onChange={(e) => onUpdateMission((m) => ({ ...m, useAStar: e.target.checked }))}
                />
              </label>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Trajectory Max Speed</span>
                  <span className="slider-val">{mission.vMax.toFixed(1)} m/s</span>
                </div>
                <input
                  type="range"
                  min={3}
                  max={24}
                  step={0.5}
                  value={mission.vMax}
                  onChange={(e) =>
                    onUpdateMission((m) => ({ ...m, vMax: parseFloat(e.target.value) }))
                  }
                />
              </div>
              <div className="slider-row">
                <div className="slider-head">
                  <span>Trajectory Max Accel</span>
                  <span className="slider-val">{mission.aMax.toFixed(1)} m/s²</span>
                </div>
                <input
                  type="range"
                  min={3}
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
                  {spec.kind === 'multirotor' ? 'Tip 130° Recovery Test' : 'Roll 75° Upset Test'}
                </button>
                <button className="sim-btn sm" onClick={onDisturbKick}>
                  Mid-Air Gust Kick
                </button>
              </div>
              <div className="slider-desc">
                Try &ldquo;Tip 130°&rdquo; on Cascade PID vs Geometric SE(3) to see large-angle recovery live.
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
                  <span>Motor Lag Multiplier</span>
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
                  <span>IMU Feedback Latency</span>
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
                      <option value={0}>Motor 1 (Rear Right) — 35% power</option>
                      <option value={1}>Motor 2 (Front Right) — 35% power</option>
                      <option value={2}>Motor 3 (Rear Left) — 35% power</option>
                      <option value={3}>Motor 4 (Front Left) — 35% power</option>
                    </>
                  ) : spec.id === 'ak_w2_mk1' ? (
                    <>
                      <option value={0}>Left Pusher — 25% power (asymmetric yaw)</option>
                      <option value={1}>Right Pusher — 25% power (asymmetric yaw)</option>
                    </>
                  ) : (
                    <option value={0}>Main Pusher — 25% power (glide test)</option>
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
                <span>Simulation Time Scale</span>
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
                <span>Keyboard (Mode 2)</span>
              </div>
              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 6, fontSize: 12 }}>
                <div><span className="kbd">W</span>/<span className="kbd">S</span> Throttle / Climb</div>
                <div><span className="kbd">↑</span>/<span className="kbd">↓</span> Pitch</div>
                <div><span className="kbd">A</span>/<span className="kbd">D</span> Yaw</div>
                <div><span className="kbd">←</span>/<span className="kbd">→</span> Roll</div>
                <div><span className="kbd">P</span> Pilot / Autopilot</div>
                <div><span className="kbd">R</span> Reset / Launch</div>
                <div><span className="kbd">C</span> Cycle Camera</div>
                <div><span className="kbd">X</span> X-Ray Vectors</div>
                <div><span className="kbd">1</span><span className="kbd">2</span><span className="kbd">3</span> Switch Vehicle</div>
                <div><span className="kbd">T</span> Top-Down Plan</div>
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
