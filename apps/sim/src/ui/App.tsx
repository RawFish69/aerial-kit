import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  AIRFRAMES,
  type FixedWingSpec,
  type MultirotorSpec,
  type VehicleId,
} from '../airframes/specs';
import { FlightAudioSynth } from '../audio/synth';
import {
  CONTROLLER_CATALOG,
  controllersForKind,
  createControllerInstance,
  createInitialGainsMap,
  defaultControllerForKind,
} from '../controllers/registry';
import {
  defaultGainsFor,
  type ControllerDebugOverlay,
  type ControllerId,
  type FlightController,
  type GainValues,
  type StickInput,
} from '../controllers/types';
import {
  loadGamepadConfig,
  pollGamepad,
  saveGamepadConfig,
  type GamepadConfig,
} from '../input/gamepad';
import { KeyboardInput } from '../input/keyboard';
import { v3Norm, v3Sub, type Vec3 } from '../math/vec3';
import { FixedWingPlant } from '../physics/fixedWing';
import { MultirotorPlant } from '../physics/multirotor';
import { DEFAULT_REALISM, type RealismConfig, type SimState } from '../physics/types';
import { routeWaypointsAStar } from '../planner/astar';
import { runControllerBenchmark, type BenchmarkRow } from '../planner/benchmark';
import { MinSnapTrajectory } from '../planner/minSnap';
import { cloneMission, defaultMissionForVehicle, PRESET_MISSIONS } from '../planner/presets';
import type { MissionPlan } from '../planner/types';
import { SimViewport, type CameraMode, type EditTool } from '../render/SimViewport';
import { terrainHeightAt, type SceneId } from '../render/terrain';
import { GhostRecorder } from '../state/ghost';
import { decodeShareHash, encodeShareHash } from '../state/shareUrl';
import { BenchmarkModal } from './BenchmarkModal';
import { ControlDrawer } from './ControlDrawer';
import { FpvOsd } from './FpvOsd';
import type { ScopePoint } from './MiniScope';
import { TopBar } from './TopBar';

const THEME_KEY = 'aerialkit.theme';
const SUBSTEP_DT = 0.0025; // 400 Hz physics

function loadInitialDark(): boolean {
  try {
    return localStorage.getItem(THEME_KEY) !== 'light';
  } catch {
    return true;
  }
}

function loadInitialState() {
  const shared = typeof window !== 'undefined' ? decodeShareHash(window.location.hash) : null;
  const vehicleId: VehicleId =
    shared && shared.vehicle in AIRFRAMES ? shared.vehicle : 'ak_q5_mk1';
  const spec = AIRFRAMES[vehicleId];
  const gainsMap = createInitialGainsMap();
  let controllerId: ControllerId = defaultControllerForKind(spec.kind, true);
  let mission: MissionPlan = defaultMissionForVehicle(vehicleId);

  if (shared) {
    if (shared.controller in CONTROLLER_CATALOG && CONTROLLER_CATALOG[shared.controller].kind === spec.kind) {
      controllerId = shared.controller;
      gainsMap[controllerId] = { ...gainsMap[controllerId], ...shared.gains };
    }
    if (shared.waypoints.length >= 2) {
      mission = {
        id: 'shared_custom',
        name: 'Shared Custom Course',
        scene: shared.scene,
        closedLoop: shared.closedLoop,
        useAStar: shared.useAStar,
        vMax: shared.vMax,
        aMax: shared.aMax,
        waypoints: shared.waypoints.map((p, i) => ({ id: `swp-${i + 1}`, position: p })),
        obstacles: shared.obstacles.map((o, i) => ({
          id: `sobs-${i + 1}`,
          kind: 'cylinder',
          centerXy: [o[0], o[1]],
          radius: o[2],
          zMin: 0,
          zMax: 9,
          label: `Pylon ${i + 1}`,
        })),
        gates: [],
      };
    }
  }
  return { vehicleId, controllerId, gainsMap, mission };
}

export function App() {
  const init = useMemo(() => loadInitialState(), []);

  const [darkMode, setDarkMode] = useState<boolean>(loadInitialDark);
  const [vehicleId, setVehicleId] = useState<VehicleId>(init.vehicleId);
  const [controllerId, setControllerId] = useState<ControllerId>(init.controllerId);
  const [gainsMap, setGainsMap] = useState<Record<ControllerId, GainValues>>(init.gainsMap);
  const [mission, setMission] = useState<MissionPlan>(init.mission);
  const [selectedWaypointId, setSelectedWaypointId] = useState<string | null>(null);
  const [editTool, setEditTool] = useState<EditTool>('none');
  const [cameraMode, setCameraMode] = useState<CameraMode>('chase');
  const [drawerOpen, setDrawerOpen] = useState<boolean>(true);
  const [showXRay, setShowXRay] = useState<boolean>(false);
  const [showControllerDebug, setShowControllerDebug] = useState<boolean>(true);
  const [showGhost, setShowGhost] = useState<boolean>(true);
  const [ghostLabel, setGhostLabel] = useState<string | null>(null);
  const [audioEnabled, setAudioEnabled] = useState<boolean>(false);
  const [realism, setRealism] = useState<RealismConfig>(DEFAULT_REALISM);
  const [simSpeed, setSimSpeed] = useState<number>(1.0);
  const [paused, setPaused] = useState<boolean>(false);
  const [showDemoBanner, setShowDemoBanner] = useState<boolean>(true);
  const [toast, setToast] = useState<string | null>(null);
  const [benchmarkRows, setBenchmarkRows] = useState<BenchmarkRow[] | null>(null);
  const [gamepadConfig, setGamepadConfig] = useState<GamepadConfig>(loadGamepadConfig);

  // Live HUD snapshot (throttled ~18 Hz for React smoothness)
  const [hudState, setHudState] = useState<SimState>(() => {
    const spec = AIRFRAMES[init.vehicleId];
    return spec.kind === 'multirotor'
      ? new MultirotorPlant(spec as MultirotorSpec).getState()
      : new FixedWingPlant(spec as FixedWingSpec).getState();
  });
  const [hudMeta, setHudMeta] = useState({
    trackErrorM: 0,
    aglM: 2,
    solveMs: 0,
    lapTimeS: 0,
    bestLapS: null as number | null,
    gatesPassed: 0,
    gamepadName: null as string | null,
    liveSticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 } as StickInput,
  });
  const [scopeSamples, setScopeSamples] = useState<ScopePoint[]>([]);

  const spec = AIRFRAMES[vehicleId];
  const activeControllerMeta = CONTROLLER_CATALOG[controllerId];
  const availableControllers = useMemo(() => controllersForKind(spec.kind), [spec.kind]);

  // Compile A* + Minimum-Snap trajectory whenever mission changes
  const trajectory = useMemo(() => {
    const routed = routeWaypointsAStar(
      mission.waypoints.map((w) => w.position),
      mission.obstacles,
      mission.closedLoop,
      mission.useAStar,
      1.15,
    );
    return MinSnapTrajectory.build(
      routed,
      { vMax: mission.vMax, aMax: mission.aMax },
      mission.closedLoop,
    );
  }, [mission]);

  // Refs for the 60fps animation / 400Hz physics loop
  const canvasHostRef = useRef<HTMLDivElement | null>(null);
  const viewportRef = useRef<SimViewport | null>(null);
  const plantRef = useRef<MultirotorPlant | FixedWingPlant>(
    spec.kind === 'multirotor'
      ? new MultirotorPlant(spec as MultirotorSpec)
      : new FixedWingPlant(spec as FixedWingSpec),
  );
  const controllerRef = useRef<FlightController>(createControllerInstance(controllerId));
  const keyboardRef = useRef<KeyboardInput>(new KeyboardInput());
  const audioRef = useRef<FlightAudioSynth>(new FlightAudioSynth());
  const ghostRef = useRef<GhostRecorder>(new GhostRecorder());

  const stateRefs = useRef({
    spec,
    controllerId,
    gains: gainsMap[controllerId],
    mission,
    trajectory,
    realism,
    simSpeed,
    paused,
    showXRay,
    showControllerDebug,
    showGhost,
    gamepadConfig,
    lastAutoControllerId: defaultControllerForKind(spec.kind, true) as ControllerId,
    nextGateIdx: 0,
    lapStartT: 0,
    bestLapS: null as number | null,
    lastDebug: undefined as ControllerDebugOverlay | undefined,
    lastSolveMs: 0,
    lastTrackErr: 0,
    lastSticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 } as StickInput,
    gamepadName: null as string | null,
  });

  // Keep refs synchronized with latest React state
  stateRefs.current.spec = spec;
  stateRefs.current.controllerId = controllerId;
  stateRefs.current.gains = gainsMap[controllerId];
  stateRefs.current.mission = mission;
  stateRefs.current.trajectory = trajectory;
  stateRefs.current.realism = realism;
  stateRefs.current.simSpeed = simSpeed;
  stateRefs.current.paused = paused;
  stateRefs.current.showXRay = showXRay;
  stateRefs.current.showControllerDebug = showControllerDebug;
  stateRefs.current.showGhost = showGhost;
  stateRefs.current.gamepadConfig = gamepadConfig;

  const showToast = useCallback((msg: string) => {
    setToast(msg);
    window.setTimeout(() => {
      setToast((cur) => (cur === msg ? null : cur));
    }, 2400);
  }, []);

  // Theme sync with Configurator via `aerialkit.theme`
  useEffect(() => {
    document.documentElement.dataset.theme = darkMode ? 'modern' : 'light';
    document.documentElement.style.colorScheme = darkMode ? 'dark' : 'light';
    try {
      localStorage.setItem(THEME_KEY, darkMode ? 'modern' : 'light');
    } catch {
      // Ignore storage errors
    }
    viewportRef.current?.setDarkMode(darkMode);
  }, [darkMode]);

  const resetVehiclePose = useCallback(
    (targetSpec: typeof spec, traj: MinSnapTrajectory, targetMission: MissionPlan) => {
      const startRef = traj.flatReference(0, true);
      const groundH = terrainHeightAt(targetMission.scene, startRef.position[0], startRef.position[1]);
      const startPos: Vec3 = [
        startRef.position[0],
        startRef.position[1],
        Math.max(groundH + (targetSpec.kind === 'fixed_wing' ? 14 : 2.2), startRef.position[2]),
      ];
      const yaw = startRef.yaw ?? 0;

      if (targetSpec.kind === 'multirotor') {
        const plant = new MultirotorPlant(targetSpec as MultirotorSpec);
        // Start closed-loop flights moving smoothly at initial trajectory velocity
        const initVel: Vec3 = targetMission.closedLoop ? startRef.velocity : [0, 0, 0];
        plant.reset(startPos, yaw, initVel);
        plantRef.current = plant;
      } else {
        const wingSpec = targetSpec as FixedWingSpec;
        const plant = new FixedWingPlant(wingSpec);
        const v0 = wingSpec.envelope.cruiseAirspeedMps;
        plant.reset(startPos, yaw, [v0 * Math.cos(yaw), v0 * Math.sin(yaw), 0]);
        plantRef.current = plant;
      }

      controllerRef.current.reset();
      keyboardRef.current.resetThrottle(targetSpec.kind === 'fixed_wing');
      ghostRef.current.startNewRun();
      viewportRef.current?.clearTrail();
      viewportRef.current?.snapCamera();
      stateRefs.current.nextGateIdx = 0;
      stateRefs.current.lapStartT = 0;
      stateRefs.current.lastDebug = undefined;
      if (targetMission.gates.length > 0) {
        viewportRef.current?.setActiveGate(targetMission.gates[0]!.id);
      }
    },
    [],
  );

  // Initialize Three.js viewport once
  useEffect(() => {
    const host = canvasHostRef.current;
    if (!host) return;
    const vp = new SimViewport(host, {
      onAddWaypoint: (posEnu) => {
        setMission((prev) => ({
          ...prev,
          id: 'custom',
          name: 'Custom Mission',
          waypoints: [...prev.waypoints, { id: `wp-${Date.now()}`, position: posEnu }],
        }));
      },
      onAddObstacle: (centerXy) => {
        setMission((prev) => ({
          ...prev,
          id: 'custom',
          name: 'Custom Mission',
          obstacles: [
            ...prev.obstacles,
            {
              id: `pylon-${Date.now()}`,
              kind: 'cylinder',
              centerXy,
              radius: 1.0,
              zMin: 0,
              zMax: 9,
              label: `Pylon ${prev.obstacles.length + 1}`,
            },
          ],
        }));
      },
      onMoveWaypoint: (id, posEnu) => {
        setMission((prev) => ({
          ...prev,
          id: 'custom',
          name: 'Custom Mission',
          waypoints: prev.waypoints.map((w) => (w.id === id ? { ...w, position: posEnu } : w)),
        }));
      },
      onSelectWaypoint: (id) => {
        setSelectedWaypointId(id);
      },
    });
    vp.setDarkMode(darkMode);
    viewportRef.current = vp;

    const detachKeys = keyboardRef.current.attach();
    return () => {
      detachKeys();
      vp.dispose();
      viewportRef.current = null;
      audioRef.current.dispose();
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  // Load 3D vehicle visual & reset plant when vehicle changes
  useEffect(() => {
    const vp = viewportRef.current;
    if (vp) {
      void vp.setVehicle(spec, import.meta.env.BASE_URL);
    }
    resetVehiclePose(spec, stateRefs.current.trajectory, stateRefs.current.mission);
  }, [spec, resetVehiclePose]);

  // Rebuild environment when scene or gates change
  useEffect(() => {
    const vp = viewportRef.current;
    if (!vp) return;
    vp.setSceneEnvironment(mission.scene, mission.gates);
    if (mission.gates.length > 0) {
      vp.setActiveGate(mission.gates[0]!.id);
    }
  }, [mission.scene, mission.gates, darkMode]);

  // Update planned trajectory curve & interactive markers live
  useEffect(() => {
    const vp = viewportRef.current;
    if (!vp) return;
    const emphasize = cameraMode === 'plan' || editTool !== 'none';
    vp.setPlannedPolyline(trajectory.samplePolyline(180));
    vp.setMissionMarkers(mission.waypoints, mission.obstacles, selectedWaypointId, emphasize);
  }, [trajectory, mission.waypoints, mission.obstacles, selectedWaypointId, cameraMode, editTool]);

  // Sync camera mode & edit tool into viewport
  useEffect(() => {
    viewportRef.current?.setCameraMode(cameraMode, plantRef.current.getState().position);
  }, [cameraMode]);

  useEffect(() => {
    viewportRef.current?.setEditTool(editTool);
  }, [editTool]);

  // Switch active controller instance cleanly without resetting flight
  const handleSelectController = useCallback((id: ControllerId) => {
    // Auto-save previous autonomous run as a ghost if it ran >3s
    const prevCtrl = CONTROLLER_CATALOG[stateRefs.current.controllerId];
    if (!prevCtrl.isManual && plantRef.current.getState().t > 3.0) {
      const g = ghostRef.current.commitAsGhost(prevCtrl.shortName);
      if (g) setGhostLabel(g.label);
    }
    controllerRef.current = createControllerInstance(id);
    setControllerId(id);
    if (!CONTROLLER_CATALOG[id].isManual) {
      stateRefs.current.lastAutoControllerId = id;
    } else {
      setShowDemoBanner(false);
    }
  }, []);

  const handleSelectVehicle = useCallback(
    (nextId: VehicleId) => {
      if (nextId === vehicleId) return;
      const nextSpec = AIRFRAMES[nextId];
      const nextCtrl = defaultControllerForKind(nextSpec.kind, !CONTROLLER_CATALOG[controllerId].isManual);
      const nextMission = defaultMissionForVehicle(nextId);
      setVehicleId(nextId);
      setControllerId(nextCtrl);
      controllerRef.current = createControllerInstance(nextCtrl);
      stateRefs.current.lastAutoControllerId = defaultControllerForKind(nextSpec.kind, true);
      setMission(nextMission);
      setSelectedWaypointId(null);
      ghostRef.current.clearGhost();
      setGhostLabel(null);
      stateRefs.current.bestLapS = null;
    },
    [vehicleId, controllerId],
  );

  const handleTogglePilotAutopilot = useCallback(() => {
    const cur = CONTROLLER_CATALOG[stateRefs.current.controllerId];
    if (cur.isManual) {
      handleSelectController(stateRefs.current.lastAutoControllerId);
    } else {
      const manualId = defaultControllerForKind(stateRefs.current.spec.kind, false);
      handleSelectController(manualId);
    }
  }, [handleSelectController]);

  // Global keyboard shortcuts (R, C, P, X, T, 1/2/3)
  useEffect(() => {
    const onKey = (ev: KeyboardEvent) => {
      if (ev.target instanceof HTMLInputElement || ev.target instanceof HTMLTextAreaElement || ev.target instanceof HTMLSelectElement) {
        return;
      }
      if (ev.code === 'KeyR') {
        resetVehiclePose(stateRefs.current.spec, stateRefs.current.trajectory, stateRefs.current.mission);
      } else if (ev.code === 'KeyC') {
        setCameraMode((prev) =>
          prev === 'chase' ? 'fpv' : prev === 'fpv' ? 'orbit' : prev === 'orbit' ? 'plan' : 'chase',
        );
      } else if (ev.code === 'KeyP') {
        handleTogglePilotAutopilot();
      } else if (ev.code === 'KeyX') {
        setShowXRay((v) => !v);
      } else if (ev.code === 'KeyT') {
        setCameraMode('plan');
        setEditTool('drag_waypoint');
      } else if (ev.code === 'Digit1') {
        handleSelectVehicle('ak_q5_mk1');
      } else if (ev.code === 'Digit2') {
        handleSelectVehicle('ak_w2_mk1');
      } else if (ev.code === 'Digit3') {
        handleSelectVehicle('ak_w1_mk1');
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [handleSelectVehicle, handleTogglePilotAutopilot, resetVehiclePose]);

  // Main 60 fps render + 400 Hz physics animation loop
  useEffect(() => {
    let rafId = 0;
    let lastMs = performance.now();
    let accum = 0;
    let hudTimer = 0;
    let scopeTimer = 0;

    const tick = (nowMs: number) => {
      rafId = requestAnimationFrame(tick);
      const dtReal = Math.min(0.05, Math.max(0.001, (nowMs - lastMs) * 0.001));
      lastMs = nowMs;

      const refs = stateRefs.current;
      const curSpec = refs.spec;
      const curCtrlMeta = CONTROLLER_CATALOG[refs.controllerId];
      const isFixedWing = curSpec.kind === 'fixed_wing';

      // Poll Gamepad & Keyboard
      const gp = pollGamepad(refs.gamepadConfig);
      refs.gamepadName = gp.connected ? gp.name : null;
      const kbSticks = keyboardRef.current.sample(dtReal, isFixedWing, refs.controllerId === 'quad_manual_acro');
      const sticks = gp.connected ? gp.sticks : kbSticks;
      refs.lastSticks = sticks;

      // Seamless handoff: if user nudges flight keys or gamepad during Autopilot Demo, hand over control!
      if (!curCtrlMeta.isManual && (keyboardRef.current.hasFlightInput() || gp.activeInput)) {
        const manualId = defaultControllerForKind(curSpec.kind, false);
        controllerRef.current = createControllerInstance(manualId);
        setControllerId(manualId);
        setShowDemoBanner(false);
        showToast(`Manual Control: ${CONTROLLER_CATALOG[manualId].shortName}`);
      }

      if (!refs.paused) {
        accum += dtReal * refs.simSpeed;
        const maxSubsteps = 16;
        let sub = 0;
        const terrainFn = (x: number, y: number) => terrainHeightAt(refs.mission.scene, x, y);

        while (accum >= SUBSTEP_DT && sub < maxSubsteps) {
          accum -= SUBSTEP_DT;
          sub++;

          const sensed = plantRef.current.getSensedState(refs.realism.imuDelayMs);
          const refNow = refs.trajectory.flatReference(sensed.t, true);
          const out = controllerRef.current.step({
            state: sensed,
            spec: curSpec,
            dt: SUBSTEP_DT,
            gains: refs.gains,
            sticks,
            ref: refNow,
            evalRefAt: (tF) => refs.trajectory.flatReference(tF, true),
            obstacles: refs.mission.obstacles,
          });

          const nextState = plantRef.current.step(out.wrench, SUBSTEP_DT, refs.realism, terrainFn);
          refs.lastDebug = out.debug;
          refs.lastSolveMs = out.solveMs;
          refs.lastTrackErr = v3Norm(v3Sub(nextState.position, refNow.position));

          ghostRef.current.record(nextState.t, nextState.position, nextState.quat);

          // Gate pass detection
          const gates = refs.mission.gates;
          if (gates.length > 0) {
            const g = gates[refs.nextGateIdx % gates.length]!;
            const dist = v3Norm(v3Sub(nextState.position, g.center));
            const passRadius = Math.max(g.widthM, g.heightM) * 0.65;
            if (dist < passRadius) {
              refs.nextGateIdx++;
              const completedLap = refs.nextGateIdx >= gates.length;
              if (completedLap) {
                const lapDur = nextState.t - refs.lapStartT;
                if (lapDur > 2.0 && (refs.bestLapS === null || lapDur < refs.bestLapS)) {
                  refs.bestLapS = lapDur;
                }
                refs.lapStartT = nextState.t;
                refs.nextGateIdx = 0;
              }
              audioRef.current.playGateChime(completedLap);
              viewportRef.current?.setActiveGate(gates[refs.nextGateIdx % gates.length]!.id);
            }
          }
        }
      }

      const curState = plantRef.current.getState();
      const vectors = plantRef.current.getPhysicsVectors();
      const ghostPose = refs.showGhost ? ghostRef.current.sampleGhostAt(curState.t, refs.mission.closedLoop) : null;

      // Render WebGL frame
      viewportRef.current?.renderFrame({
        state: curState,
        spec: curSpec,
        dtReal: refs.paused ? 0 : dtReal * refs.simSpeed,
        vectors,
        debug: refs.lastDebug,
        showDebug: refs.showControllerDebug,
        showXRay: refs.showXRay,
        ghostPose,
      });

      // Synthesized Web Audio
      const motorAvg =
        curState.motorOutputs.reduce((a, b) => a + b, 0) / Math.max(1, curState.motorOutputs.length);
      audioRef.current.update({
        motorAvg,
        airspeed: curState.airspeed,
        isFixedWing,
        stalled: curState.stalled,
        paused: refs.paused,
      });

      // Throttled HUD & Mini-Scope updates (~18 Hz / ~10 Hz)
      hudTimer += dtReal;
      if (hudTimer >= 0.055) {
        hudTimer = 0;
        const gZ = terrainHeightAt(refs.mission.scene, curState.position[0], curState.position[1]);
        setHudState({ ...curState });
        setHudMeta({
          trackErrorM: refs.lastTrackErr,
          aglM: Math.max(0, curState.position[2] - gZ),
          solveMs: refs.lastSolveMs,
          lapTimeS: Math.max(0, curState.t - refs.lapStartT),
          bestLapS: refs.bestLapS,
          gatesPassed: refs.nextGateIdx,
          gamepadName: refs.gamepadName,
          liveSticks: { ...refs.lastSticks },
        });
      }

      scopeTimer += dtReal;
      if (scopeTimer >= 0.1 && !refs.paused) {
        scopeTimer = 0;
        const maxMot = Math.max(...curState.motorOutputs, 0);
        setScopeSamples((prev) => {
          const next = [
            ...prev,
            {
              t: curState.t,
              trackErr: refs.lastTrackErr,
              speed: curState.airspeed,
              maxMotor: maxMot,
            },
          ];
          return next.length > 90 ? next.slice(next.length - 90) : next;
        });
      }
    };

    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [showToast]);

  const handleShareLink = useCallback(() => {
    const hash = encodeShareHash(vehicleId, controllerId, gainsMap[controllerId], mission);
    const url = `${window.location.origin}${window.location.pathname}${hash}`;
    window.history.replaceState(null, '', hash);
    if (navigator.clipboard?.writeText) {
      void navigator.clipboard.writeText(url);
    }
    showToast('Shareable course & tuning link copied to clipboard!');
  }, [vehicleId, controllerId, gainsMap, mission, showToast]);

  const handleRunBenchmark = useCallback(() => {
    const rows = runControllerBenchmark(
      spec,
      trajectory,
      mission.obstacles,
      gainsMap,
      realism,
      (x, y) => terrainHeightAt(mission.scene, x, y),
    );
    setBenchmarkRows(rows);
  }, [spec, trajectory, mission, gainsMap, realism]);

  const handleToggleAudio = useCallback(() => {
    const next = !audioEnabled;
    audioRef.current.setEnabled(next);
    setAudioEnabled(next);
  }, [audioEnabled]);

  return (
    <div className="sim-shell">
      <div className="sim-canvas-host" ref={canvasHostRef} />

      <TopBar
        vehicleId={vehicleId}
        onSelectVehicle={handleSelectVehicle}
        controllers={availableControllers}
        controllerId={controllerId}
        onSelectController={handleSelectController}
        cameraMode={cameraMode}
        onSelectCamera={setCameraMode}
        isManual={activeControllerMeta.isManual}
        onTogglePilotAutopilot={handleTogglePilotAutopilot}
        onReset={() => resetVehiclePose(spec, trajectory, mission)}
        showXRay={showXRay}
        onToggleXRay={() => setShowXRay((v) => !v)}
        audioEnabled={audioEnabled}
        onToggleAudio={handleToggleAudio}
        onShareLink={handleShareLink}
        darkMode={darkMode}
        onToggleTheme={() => setDarkMode((d) => !d)}
        drawerOpen={drawerOpen}
        onToggleDrawer={() => setDrawerOpen((o) => !o)}
      />

      {toast && <div className="toast">{toast}</div>}

      <FpvOsd
        state={hudState}
        spec={spec}
        cameraMode={cameraMode}
        controllerName={activeControllerMeta.shortName}
        isManual={activeControllerMeta.isManual}
        trackErrorM={hudMeta.trackErrorM}
        aglM={hudMeta.aglM}
        solveMs={hudMeta.solveMs}
        lapTimeS={hudMeta.lapTimeS}
        bestLapS={hudMeta.bestLapS}
        gatesPassed={hudMeta.gatesPassed}
        totalGates={mission.gates.length}
        gamepadName={hudMeta.gamepadName}
        showDemoBanner={showDemoBanner}
        ghostLabel={showGhost ? ghostLabel : null}
        onTakeControl={() => {
          const manualId = defaultControllerForKind(spec.kind, false);
          handleSelectController(manualId);
          setShowDemoBanner(false);
        }}
        onReset={() => resetVehiclePose(spec, trajectory, mission)}
      />

      {drawerOpen && (
        <ControlDrawer
          spec={spec}
          controller={activeControllerMeta}
          gains={gainsMap[controllerId]}
          onChangeGain={(key, val) =>
            setGainsMap((prev) => ({
              ...prev,
              [controllerId]: { ...prev[controllerId], [key]: val },
            }))
          }
          onResetGains={() =>
            setGainsMap((prev) => ({
              ...prev,
              [controllerId]: defaultGainsFor(activeControllerMeta),
            }))
          }
          onApplyPreset={(cid, overrides) => {
            setGainsMap((prev) => ({
              ...prev,
              [cid]: { ...defaultGainsFor(CONTROLLER_CATALOG[cid]), ...overrides },
            }));
            handleSelectController(cid);
            showToast(`Loaded preset on ${CONTROLLER_CATALOG[cid].shortName}`);
          }}
          showControllerDebug={showControllerDebug}
          onToggleControllerDebug={() => setShowControllerDebug((v) => !v)}
          showGhost={showGhost}
          ghostLabel={ghostLabel}
          onToggleGhost={() => setShowGhost((v) => !v)}
          onSaveGhostNow={() => {
            const g = ghostRef.current.commitAsGhost(activeControllerMeta.shortName);
            if (g) {
              setGhostLabel(g.label);
              setShowGhost(true);
              showToast(`Saved "${g.label}" (${g.durationS.toFixed(1)}s) as ghost!`);
            } else {
              showToast('Let the aircraft fly for a second before saving a ghost.');
            }
          }}
          onClearGhost={() => {
            ghostRef.current.clearGhost();
            setGhostLabel(null);
          }}
          onRunBenchmark={handleRunBenchmark}
          scopeSamples={scopeSamples}
          mission={mission}
          selectedWaypointId={selectedWaypointId}
          editTool={editTool}
          onSelectEditTool={setEditTool}
          onSelectPresetMission={(id) => {
            const found = PRESET_MISSIONS.find((m) => m.id === id);
            if (found) {
              const cloned = cloneMission(found);
              setMission(cloned);
              setSelectedWaypointId(null);
              stateRefs.current.bestLapS = null;
              const routed = routeWaypointsAStar(
                cloned.waypoints.map((w) => w.position),
                cloned.obstacles,
                cloned.closedLoop,
                cloned.useAStar,
              );
              const traj = MinSnapTrajectory.build(routed, { vMax: cloned.vMax, aMax: cloned.aMax }, cloned.closedLoop);
              resetVehiclePose(spec, traj, cloned);
            }
          }}
          onSelectScene={(scene: SceneId) => {
            setMission((prev) => ({ ...prev, scene }));
          }}
          onUpdateMission={(updater) => setMission(updater)}
          onEnterPlanView={() => {
            setCameraMode('plan');
            setEditTool('drag_waypoint');
          }}
          realism={realism}
          onChangeRealism={(patch) => setRealism((prev) => ({ ...prev, ...patch }))}
          onResetRealism={() => setRealism(DEFAULT_REALISM)}
          onDisturbKick={() => {
            plantRef.current.applyDisturbance([4.2, -3.5, 1.5], [2.5, -1.8, 1.2]);
            showToast('Applied mid-air gust impulse!');
          }}
          onDisturbFlip={() => {
            const deg = spec.kind === 'multirotor' ? 130 : 75;
            plantRef.current.applyFlipDisturbance(deg);
            showToast(`Applied ${deg}° roll upset disturbance!`);
          }}
          simSpeed={simSpeed}
          paused={paused}
          onChangeSimSpeed={(spd) => {
            setPaused(false);
            setSimSpeed(spd);
          }}
          onTogglePause={() => setPaused((p) => !p)}
          gamepadConfig={gamepadConfig}
          onChangeGamepadConfig={(patch) => {
            setGamepadConfig((prev) => {
              const next = { ...prev, ...patch };
              saveGamepadConfig(next);
              return next;
            });
          }}
          gamepadName={hudMeta.gamepadName}
          liveSticks={hudMeta.liveSticks}
        />
      )}

      {benchmarkRows && (
        <BenchmarkModal
          rows={benchmarkRows}
          vehicleLabel={spec.label}
          missionName={mission.name}
          activeControllerId={controllerId}
          onSelectController={handleSelectController}
          onClose={() => setBenchmarkRows(null)}
        />
      )}
    </div>
  );
}
