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
import { planSegmentAStar, routeWaypointsAStar } from '../planner/astar';
import { runControllerBenchmark, type BenchmarkRow } from '../planner/benchmark';
import { MinSnapTrajectory } from '../planner/minSnap';
import { cloneMission, defaultMissionForVehicle, PRESET_MISSIONS } from '../planner/presets';
import type { MissionPlan } from '../planner/types';
import { SimViewport, type CameraMode, type EditTool } from '../render/SimViewport';
import {
  STATIC_WORLD_OBSTACLES,
  terrainHeightAt,
  WORLD_ZONES,
  type WorldLandmarkZone,
} from '../render/terrain';
import { GhostRecorder } from '../state/ghost';
import { decodeShareHash, encodeShareHash } from '../state/shareUrl';
import { BenchmarkModal } from './BenchmarkModal';
import { ControlDrawer } from './ControlDrawer';
import { FpvOsd } from './FpvOsd';
import type { ScopePoint } from './MiniScope';
import { TopBar, type AppMode } from './TopBar';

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
        scene: 'open_world',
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
          zMin: 2.0,
          zMax: 12.0,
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
  const [cameraMode, setCameraMode] = useState<CameraMode>('follow');
  // Collapsed by default so 95% of the viewport is the 600 m sunlit world!
  const [drawerOpen, setDrawerOpen] = useState<boolean>(false);
  const [plannerBarOpen, setPlannerBarOpen] = useState<boolean>(false);
  const [showXRay, setShowXRay] = useState<boolean>(false);
  const [showControllerDebug, setShowControllerDebug] = useState<boolean>(true);
  const [showGhost, setShowGhost] = useState<boolean>(true);
  const [ghostLabel, setGhostLabel] = useState<string | null>(null);
  const [audioEnabled, setAudioEnabled] = useState<boolean>(false);
  const [realism, setRealism] = useState<RealismConfig>(DEFAULT_REALISM);
  const [simSpeed, setSimSpeed] = useState<number>(1.0);
  const [paused, setPaused] = useState<boolean>(false);
  const [toast, setToast] = useState<string | null>(null);
  const [benchmarkRows, setBenchmarkRows] = useState<BenchmarkRow[] | null>(null);
  const [gamepadConfig, setGamepadConfig] = useState<GamepadConfig>(loadGamepadConfig);

  const [hudState, setHudState] = useState<SimState>(() => {
    const spec = AIRFRAMES[init.vehicleId];
    return spec.kind === 'multirotor'
      ? new MultirotorPlant(spec as MultirotorSpec).getState()
      : new FixedWingPlant(spec as FixedWingSpec).getState();
  });
  const [hudMeta, setHudMeta] = useState({
    trackErrorM: 0,
    aglM: 3,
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

  const appMode: AppMode = plannerBarOpen
    ? 'planner'
    : activeControllerMeta.isManual
      ? 'manual'
      : 'autopilot';

  const allObstacles = useMemo(
    () => [...STATIC_WORLD_OBSTACLES, ...mission.obstacles],
    [mission.obstacles],
  );

  // Compile A* + Minimum-Snap trajectory for mission waypoints (used when not in live click-to-fly override)
  const missionTrajectory = useMemo(() => {
    const terrainFn = (x: number, y: number) => terrainHeightAt('open_world', x, y);
    const minAgl = spec.kind === 'fixed_wing' ? 10.0 : 2.8;
    const clearance = spec.kind === 'fixed_wing' ? 4.5 : 1.7;
    const routed = routeWaypointsAStar(
      mission.waypoints.map((w) => w.position),
      allObstacles,
      mission.closedLoop,
      mission.useAStar,
      clearance,
      terrainFn,
      minAgl,
    );
    return MinSnapTrajectory.build(
      routed,
      { vMax: mission.vMax, aMax: mission.aMax },
      mission.closedLoop,
      {
        endLoiterRadiusM: !mission.closedLoop && spec.kind === 'fixed_wing' ? 28 : 0,
        endLoiterSpeedMps: spec.kind === 'fixed_wing' ? (spec as FixedWingSpec).envelope.cruiseAirspeedMps : 0,
      },
    );
  }, [mission, allObstacles, spec]);

  // Live active trajectory (either missionTrajectory OR an instant click-to-fly dynamic route)
  const [activeTrajectory, setActiveTrajectory] = useState<MinSnapTrajectory>(missionTrajectory);
  const trajStartTRef = useRef<number>(0);

  // Sync missionTrajectory whenever user changes mission presets or edits waypoints
  useEffect(() => {
    setActiveTrajectory(missionTrajectory);
    trajStartTRef.current = 0;
  }, [missionTrajectory]);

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
    allObstacles,
    trajectory: activeTrajectory,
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

  stateRefs.current.spec = spec;
  stateRefs.current.controllerId = controllerId;
  stateRefs.current.gains = gainsMap[controllerId];
  stateRefs.current.mission = mission;
  stateRefs.current.allObstacles = allObstacles;
  stateRefs.current.trajectory = activeTrajectory;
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
    }, 2800);
  }, []);

  useEffect(() => {
    document.documentElement.dataset.theme = darkMode ? 'modern' : 'light';
    document.documentElement.style.colorScheme = darkMode ? 'dark' : 'light';
    try {
      localStorage.setItem(THEME_KEY, darkMode ? 'modern' : 'light');
    } catch {
      // Ignore
    }
    viewportRef.current?.setDarkMode(darkMode);
  }, [darkMode]);

  const resetVehiclePose = useCallback(
    (targetSpec: typeof spec, traj: MinSnapTrajectory, targetMission: MissionPlan) => {
      // Start slightly ahead of WP 0 on race circuits so Gate 1 isn't clipping the camera lens!
      const tOffset = targetMission.closedLoop && targetMission.gates.length > 0 ? 0.45 : 0;
      const startRef = traj.flatReference(tOffset, true);
      const groundH = terrainHeightAt('open_world', startRef.position[0], startRef.position[1]);
      const startPos: Vec3 = [
        startRef.position[0],
        startRef.position[1],
        Math.max(groundH + (targetSpec.kind === 'fixed_wing' ? 12 : 2.5), startRef.position[2]),
      ];
      const yaw = startRef.yaw ?? 0;

      if (targetSpec.kind === 'multirotor') {
        const plant = new MultirotorPlant(targetSpec as MultirotorSpec);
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

      trajStartTRef.current = -tOffset;
      controllerRef.current.reset();
      keyboardRef.current.resetThrottle(targetSpec.kind === 'fixed_wing');
      ghostRef.current.startNewRun();
      viewportRef.current?.clearTrail();
      viewportRef.current?.snapCamera();
      stateRefs.current.nextGateIdx = targetMission.gates.length > 1 ? 1 : 0;
      stateRefs.current.lapStartT = 0;
      stateRefs.current.lastDebug = undefined;
      if (targetMission.gates.length > 0) {
        viewportRef.current?.setActiveGate(targetMission.gates[stateRefs.current.nextGateIdx]!.id);
      }
    },
    [],
  );

  /**
   * Core open-world feature: Right-click (or click in Fly-To mode) ANYWHERE on the 600 m map ->
   * runs 3D terrain + obstacle A* from the aircraft's live pose to that target, compiles a
   * smooth velocity-matched MinSnap path, drops the 3D Goal Beacon, and flies there immediately!
   */
  const handleFlyToPoint = useCallback(
    (targetEnu: Vec3) => {
      const refs = stateRefs.current;
      const curState = plantRef.current.getState();
      const curSpec = refs.spec;
      const terrainFn = (x: number, y: number) => terrainHeightAt('open_world', x, y);
      const clearance = curSpec.kind === 'fixed_wing' ? 4.5 : 1.9;
      const minAgl = curSpec.kind === 'fixed_wing' ? 11.0 : 3.2;

      const routed = planSegmentAStar(
        curState.position,
        targetEnu,
        refs.allObstacles,
        clearance,
        undefined,
        terrainFn,
        minAgl,
      );

      const vMax = curSpec.kind === 'fixed_wing' ? (curSpec as FixedWingSpec).envelope.cruiseAirspeedMps : Math.max(10, refs.mission.vMax);
      const aMax = curSpec.kind === 'fixed_wing' ? 11.0 : Math.max(10, refs.mission.aMax);
      const dynTraj = MinSnapTrajectory.build(routed, { vMax, aMax }, false, {
        startVel: curState.velocity,
        endLoiterRadiusM: curSpec.kind === 'fixed_wing' ? 28 : 0,
        endLoiterSpeedMps: vMax,
      });

      trajStartTRef.current = curState.t;
      setActiveTrajectory(dynTraj);
      stateRefs.current.trajectory = dynTraj;
      viewportRef.current?.setGoalBeacon(targetEnu);
      viewportRef.current?.setPlannedPolyline(dynTraj.samplePolyline(180));

      // Automatically engage autopilot if currently in Manual mode
      if (CONTROLLER_CATALOG[refs.controllerId].isManual) {
        const autoId = refs.lastAutoControllerId;
        controllerRef.current = createControllerInstance(autoId);
        setControllerId(autoId);
      } else {
        controllerRef.current.reset();
      }

      const dist = Math.round(v3Norm(v3Sub(targetEnu, curState.position)));
      const turns = Math.max(0, routed.length - 2);
      showToast(
        `A* routed ${dist} m (${turns > 0 ? `avoiding ${turns} turn(s)` : 'clear line'}) — flying to beacon!`,
      );
    },
    [showToast],
  );

  // Initialize Three.js viewport once
  useEffect(() => {
    const host = canvasHostRef.current;
    if (!host) return;
    const vp = new SimViewport(host, {
      onFlyToPoint: handleFlyToPoint,
      onAddWaypoint: (posEnu) => {
        setMission((prev) => ({
          ...prev,
          id: 'custom',
          name: 'Custom Open-World Path',
          goalBeacon: null,
          waypoints: [...prev.waypoints, { id: `wp-${Date.now()}`, position: posEnu }],
        }));
      },
      onAddObstacle: (centerXy) => {
        setMission((prev) => ({
          ...prev,
          id: 'custom',
          name: 'Custom Open-World Path',
          obstacles: [
            ...prev.obstacles,
            {
              id: `pylon-${Date.now()}`,
              kind: 'cylinder',
              centerXy,
              radius: 1.1,
              zMin: terrainHeightAt('open_world', centerXy[0], centerXy[1]),
              zMax: terrainHeightAt('open_world', centerXy[0], centerXy[1]) + 11,
              label: `Pylon ${prev.obstacles.length + 1}`,
            },
          ],
        }));
      },
      onMoveWaypoint: (id, posEnu) => {
        setMission((prev) => ({
          ...prev,
          id: 'custom',
          name: 'Custom Open-World Path',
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
  }, [handleFlyToPoint]);

  // Load 3D vehicle visual & reset pose when vehicle changes
  useEffect(() => {
    const vp = viewportRef.current;
    if (vp) {
      void vp.setVehicle(spec, import.meta.env.BASE_URL);
      vp.setGoalBeacon(null);
    }
    resetVehiclePose(spec, stateRefs.current.trajectory, stateRefs.current.mission);
  }, [spec, resetVehiclePose]);

  // Rebuild environment when gates or theme change
  useEffect(() => {
    const vp = viewportRef.current;
    if (!vp) return;
    vp.setSceneEnvironment('open_world', mission.gates);
    if (mission.gates.length > 0) {
      vp.setActiveGate(mission.gates[0]!.id);
    }
  }, [mission.gates, darkMode]);

  // Update planned 3D tube & interactive markers live
  useEffect(() => {
    const vp = viewportRef.current;
    if (!vp) return;
    const emphasize = plannerBarOpen || cameraMode === 'map' || (editTool !== 'none' && editTool !== 'fly_to');
    vp.setPlannedPolyline(activeTrajectory.samplePolyline(180));
    vp.setMissionMarkers(mission.waypoints, mission.obstacles, selectedWaypointId, emphasize);
  }, [activeTrajectory, mission.waypoints, mission.obstacles, selectedWaypointId, plannerBarOpen, cameraMode, editTool]);

  useEffect(() => {
    viewportRef.current?.setCameraMode(cameraMode, plantRef.current.getState().position);
  }, [cameraMode]);

  useEffect(() => {
    viewportRef.current?.setEditTool(editTool);
  }, [editTool]);

  const handleSelectController = useCallback((id: ControllerId) => {
    const prevCtrl = CONTROLLER_CATALOG[stateRefs.current.controllerId];
    if (!prevCtrl.isManual && plantRef.current.getState().t > 3.0) {
      const g = ghostRef.current.commitAsGhost(prevCtrl.shortName);
      if (g) setGhostLabel(g.label);
    }
    controllerRef.current = createControllerInstance(id);
    setControllerId(id);
    if (!CONTROLLER_CATALOG[id].isManual) {
      stateRefs.current.lastAutoControllerId = id;
    }
  }, []);

  const handleSelectAppMode = useCallback(
    (mode: AppMode) => {
      if (mode === 'planner') {
        setPlannerBarOpen(true);
        setEditTool('fly_to');
        setCameraMode('map');
      } else if (mode === 'manual') {
        setPlannerBarOpen(false);
        setEditTool('none');
        if (cameraMode === 'map') setCameraMode('follow');
        const manualId = defaultControllerForKind(stateRefs.current.spec.kind, false);
        handleSelectController(manualId);
      } else {
        setPlannerBarOpen(false);
        setEditTool('none');
        if (cameraMode === 'map') setCameraMode('follow');
        handleSelectController(stateRefs.current.lastAutoControllerId);
      }
    },
    [cameraMode, handleSelectController],
  );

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

  const handleJumpToZone = useCallback(
    (zone: WorldLandmarkZone) => {
      const curSpec = stateRefs.current.spec;
      if (cameraMode === 'map' || cameraMode === 'free') {
        viewportRef.current?.focusZone(zone.focusEnu);
      } else {
        if (curSpec.kind === 'multirotor') {
          (plantRef.current as MultirotorPlant).reset(zone.spawnEnu, zone.spawnYawRad, [0, 0, 0]);
        } else {
          const v0 = (curSpec as FixedWingSpec).envelope.cruiseAirspeedMps;
          const y = zone.spawnYawRad;
          (plantRef.current as FixedWingPlant).reset(zone.spawnEnu, y, [v0 * Math.cos(y), v0 * Math.sin(y), 0]);
        }
        viewportRef.current?.clearTrail();
        viewportRef.current?.snapCamera();
      }
      showToast(`Jumped to ${zone.label}`);
    },
    [cameraMode, showToast],
  );

  // Global keyboard shortcuts
  useEffect(() => {
    const onKey = (ev: KeyboardEvent) => {
      if (ev.target instanceof HTMLInputElement || ev.target instanceof HTMLTextAreaElement || ev.target instanceof HTMLSelectElement) {
        return;
      }
      if (ev.code === 'KeyR') {
        viewportRef.current?.setGoalBeacon(null);
        setActiveTrajectory(missionTrajectory);
        resetVehiclePose(stateRefs.current.spec, missionTrajectory, stateRefs.current.mission);
      } else if (ev.code === 'KeyC') {
        setCameraMode((prev) =>
          prev === 'follow' ? 'fpv' : prev === 'fpv' ? 'free' : prev === 'free' ? 'map' : 'follow',
        );
      } else if (ev.code === 'KeyP') {
        handleSelectAppMode(CONTROLLER_CATALOG[stateRefs.current.controllerId].isManual ? 'autopilot' : 'manual');
      } else if (ev.code === 'KeyX') {
        setShowXRay((v) => !v);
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
  }, [handleSelectAppMode, handleSelectVehicle, missionTrajectory, resetVehiclePose]);

  // Main 60 fps render + 400 Hz physics loop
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

      const gp = pollGamepad(refs.gamepadConfig);
      refs.gamepadName = gp.connected ? gp.name : null;
      const kbSticks = keyboardRef.current.sample(dtReal, isFixedWing, refs.controllerId === 'quad_manual_acro');
      const sticks = gp.connected ? gp.sticks : kbSticks;
      refs.lastSticks = sticks;

      // Seamless handoff to Manual when pilot touches flight keys or gamepad
      if (!curCtrlMeta.isManual && (keyboardRef.current.hasFlightInput() || gp.activeInput)) {
        const manualId = defaultControllerForKind(curSpec.kind, false);
        controllerRef.current = createControllerInstance(manualId);
        setControllerId(manualId);
        setPlannerBarOpen(false);
        showToast(`Manual Control: ${CONTROLLER_CATALOG[manualId].shortName}`);
      }

      if (!refs.paused) {
        accum += dtReal * refs.simSpeed;
        const maxSubsteps = 16;
        let sub = 0;
        const terrainFn = (x: number, y: number) => terrainHeightAt('open_world', x, y);

        while (accum >= SUBSTEP_DT && sub < maxSubsteps) {
          accum -= SUBSTEP_DT;
          sub++;

          const sensed = plantRef.current.getSensedState(refs.realism.imuDelayMs);
          const tTraj = Math.max(0, sensed.t - trajStartTRef.current);
          const refNow = refs.trajectory.flatReference(tTraj, true);
          const out = controllerRef.current.step({
            state: sensed,
            spec: curSpec,
            dt: SUBSTEP_DT,
            gains: refs.gains,
            sticks,
            ref: refNow,
            evalRefAt: (tFuture) => refs.trajectory.flatReference(Math.max(0, tFuture - trajStartTRef.current), true),
            obstacles: refs.allObstacles,
          });

          const nextState = plantRef.current.step(out.wrench, SUBSTEP_DT, refs.realism, terrainFn);
          refs.lastDebug = out.debug;
          refs.lastSolveMs = out.solveMs;
          refs.lastTrackErr = v3Norm(v3Sub(nextState.position, refNow.position));

          ghostRef.current.record(nextState.t, nextState.position, nextState.quat);

          const gates = refs.mission.gates;
          if (gates.length > 0) {
            const g = gates[refs.nextGateIdx % gates.length]!;
            const dist = v3Norm(v3Sub(nextState.position, g.center));
            const passRadius = Math.max(g.widthM, g.heightM) * 0.68;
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

      viewportRef.current?.renderFrame({
        state: curState,
        spec: curSpec,
        dtReal: refs.paused ? 0 : dtReal * refs.simSpeed,
        tWallSec: nowMs * 0.001,
        windSpeed: refs.realism.windSpeedMps,
        windDirDeg: refs.realism.windDirDeg,
        vectors,
        debug: refs.lastDebug,
        showDebug: refs.showControllerDebug,
        showXRay: refs.showXRay,
        ghostPose,
      });

      const motorAvg =
        curState.motorOutputs.reduce((a, b) => a + b, 0) / Math.max(1, curState.motorOutputs.length);
      audioRef.current.update({
        motorAvg,
        airspeed: curState.airspeed,
        isFixedWing,
        stalled: curState.stalled,
        paused: refs.paused,
      });

      hudTimer += dtReal;
      if (hudTimer >= 0.055) {
        hudTimer = 0;
        const gZ = terrainHeightAt('open_world', curState.position[0], curState.position[1]);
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
            { t: curState.t, trackErr: refs.lastTrackErr, speed: curState.airspeed, maxMotor: maxMot },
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
    showToast('Shareable open-world course & tuning link copied!');
  }, [vehicleId, controllerId, gainsMap, mission, showToast]);

  const handleRunBenchmark = useCallback(() => {
    const rows = runControllerBenchmark(
      spec,
      activeTrajectory,
      allObstacles,
      gainsMap,
      realism,
      (x, y) => terrainHeightAt('open_world', x, y),
    );
    setBenchmarkRows(rows);
  }, [spec, activeTrajectory, allObstacles, gainsMap, realism]);

  const handleSaveGhost = useCallback(() => {
    const g = ghostRef.current.commitAsGhost(activeControllerMeta.shortName);
    if (g) {
      setGhostLabel(g.label);
      setShowGhost(true);
      showToast(`Saved "${g.label}" (${g.durationS.toFixed(1)}s) as ghost!`);
    } else {
      showToast('Let the aircraft fly for a second before saving a ghost.');
    }
  }, [activeControllerMeta.shortName, showToast]);

  const handleDisturbFlip = useCallback(() => {
    const deg = spec.kind === 'multirotor' ? 130 : 75;
    plantRef.current.applyFlipDisturbance(deg);
    showToast(`Applied ${deg}° roll upset disturbance!`);
  }, [spec.kind, showToast]);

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
        appMode={appMode}
        onSelectAppMode={handleSelectAppMode}
        cameraMode={cameraMode}
        onSelectCamera={setCameraMode}
        onReset={() => {
          viewportRef.current?.setGoalBeacon(null);
          setActiveTrajectory(missionTrajectory);
          resetVehiclePose(spec, missionTrajectory, mission);
        }}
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

      {/* Clean Floating Path Planner Ribbon when in Path Planner mode */}
      {plannerBarOpen && (
        <div className="planner-ribbon">
          <button
            className={`sim-btn sm ${editTool === 'fly_to' ? 'ok-solid' : ''}`}
            onClick={() => setEditTool(editTool === 'fly_to' ? 'none' : 'fly_to')}
          >
            Click: Fly Here (A*)
          </button>
          <button
            className={`sim-btn sm ${editTool === 'add_waypoint' ? 'active' : ''}`}
            onClick={() => setEditTool(editTool === 'add_waypoint' ? 'none' : 'add_waypoint')}
          >
            + Chain Waypoint
          </button>
          <button
            className={`sim-btn sm ${editTool === 'drag_waypoint' ? 'active' : ''}`}
            onClick={() => setEditTool(editTool === 'drag_waypoint' ? 'none' : 'drag_waypoint')}
          >
            Drag Waypoints
          </button>
          <button
            className={`sim-btn sm ${editTool === 'add_obstacle' ? 'active' : ''}`}
            onClick={() => setEditTool(editTool === 'add_obstacle' ? 'none' : 'add_obstacle')}
          >
            + Drop Pylon
          </button>
          <span style={{ borderLeft: '1px solid var(--border)', height: 18, margin: '0 2px' }} />
          {WORLD_ZONES.map((z) => (
            <button key={z.id} className="sim-btn sm" onClick={() => handleJumpToZone(z)}>
              {z.label}
            </button>
          ))}
        </div>
      )}

      {toast && <div className="toast">{toast}</div>}

      <FpvOsd
        state={hudState}
        spec={spec}
        cameraMode={cameraMode}
        controllers={availableControllers}
        activeController={activeControllerMeta}
        onSelectController={handleSelectController}
        editTool={editTool}
        onToggleFlyToTool={() => setEditTool((t) => (t === 'fly_to' ? 'none' : 'fly_to'))}
        onDisturbFlip={handleDisturbFlip}
        onRunBenchmark={handleRunBenchmark}
        onSaveGhost={handleSaveGhost}
        onOpenTuner={() => setDrawerOpen(true)}
        trackErrorM={hudMeta.trackErrorM}
        aglM={hudMeta.aglM}
        solveMs={hudMeta.solveMs}
        lapTimeS={hudMeta.lapTimeS}
        bestLapS={hudMeta.bestLapS}
        gatesPassed={hudMeta.gatesPassed}
        totalGates={mission.gates.length}
        gamepadName={hudMeta.gamepadName}
        ghostLabel={showGhost ? ghostLabel : null}
        liveSticks={hudMeta.liveSticks}
        onReset={() => {
          viewportRef.current?.setGoalBeacon(null);
          setActiveTrajectory(missionTrajectory);
          resetVehiclePose(spec, missionTrajectory, mission);
        }}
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
          onSaveGhostNow={handleSaveGhost}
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
              viewportRef.current?.setGoalBeacon(null);
              stateRefs.current.bestLapS = null;
              const terrainFn = (x: number, y: number) => terrainHeightAt('open_world', x, y);
              const routed = routeWaypointsAStar(
                cloned.waypoints.map((w) => w.position),
                [...STATIC_WORLD_OBSTACLES, ...cloned.obstacles],
                cloned.closedLoop,
                cloned.useAStar,
                spec.kind === 'fixed_wing' ? 4.5 : 1.7,
                terrainFn,
                spec.kind === 'fixed_wing' ? 10 : 2.8,
              );
              const traj = MinSnapTrajectory.build(routed, { vMax: cloned.vMax, aMax: cloned.aMax }, cloned.closedLoop);
              setActiveTrajectory(traj);
              resetVehiclePose(spec, traj, cloned);
            }
          }}
          onJumpToZone={handleJumpToZone}
          onUpdateMission={(updater) => setMission(updater)}
          onEnterMapView={() => {
            setCameraMode('map');
            setPlannerBarOpen(true);
            setEditTool('fly_to');
          }}
          realism={realism}
          onChangeRealism={(patch) => setRealism((prev) => ({ ...prev, ...patch }))}
          onResetRealism={() => setRealism(DEFAULT_REALISM)}
          onDisturbKick={() => {
            plantRef.current.applyDisturbance([4.2, -3.5, 1.5], [2.5, -1.8, 1.2]);
            showToast('Applied mid-air gust impulse!');
          }}
          onDisturbFlip={handleDisturbFlip}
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
