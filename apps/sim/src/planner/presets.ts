import type { VehicleId } from '../airframes/specs';
import type { GateSpec, MissionPlan, Obstacle, Waypoint } from './types';

function makeGatesFromLoop(waypoints: readonly Waypoint[]): GateSpec[] {
  const gates: GateSpec[] = [];
  for (let i = 0; i < waypoints.length; i++) {
    const prev = waypoints[(i - 1 + waypoints.length) % waypoints.length]!.position;
    const cur = waypoints[i]!.position;
    const next = waypoints[(i + 1) % waypoints.length]!.position;
    const dx = next[0] - prev[0];
    const dy = next[1] - prev[1];
    gates.push({
      id: `gate-${i + 1}`,
      center: [cur[0], cur[1], cur[2]],
      yawRad: Math.atan2(dy, dx),
      widthM: 4.4,
      heightM: 3.4,
    });
  }
  return gates;
}

const RACE_WAYPOINTS: Waypoint[] = [
  { id: 'wp-1', position: [0, -14, 3.0] },
  { id: 'wp-2', position: [17, -9, 3.6] },
  { id: 'wp-3', position: [21, 9, 4.4] },
  { id: 'wp-4', position: [3, 16, 3.4] },
  { id: 'wp-5', position: [-16, 8, 4.0] },
  { id: 'wp-6', position: [-15, -9, 3.0] },
];

const RACE_OBSTACLES: Obstacle[] = [
  { id: 'pylon-1', kind: 'cylinder', centerXy: [10, 11], radius: 0.75, zMin: 0, zMax: 8, label: 'Slalom Pylon A' },
  { id: 'pylon-2', kind: 'cylinder', centerXy: [-6, 13], radius: 0.75, zMin: 0, zMax: 8, label: 'Slalom Pylon B' },
  { id: 'pylon-3', kind: 'cylinder', centerXy: [6, -12], radius: 0.75, zMin: 0, zMax: 8, label: 'Apex Pylon' },
];

const SLALOM_WAYPOINTS: Waypoint[] = [
  { id: 'sl-1', position: [-20, -6, 3.2] },
  { id: 'sl-2', position: [-10, 4, 3.6] },
  { id: 'sl-3', position: [0, -5, 3.2] },
  { id: 'sl-4', position: [10, 5, 4.0] },
  { id: 'sl-5', position: [21, -2, 3.4] },
  { id: 'sl-6', position: [12, -13, 3.8] },
  { id: 'sl-7', position: [-8, -14, 3.2] },
];

const SLALOM_OBSTACLES: Obstacle[] = [
  { id: 'obs-1', kind: 'cylinder', centerXy: [-15, -1], radius: 1.0, zMin: 0, zMax: 9, label: 'Pylon 1' },
  { id: 'obs-2', kind: 'cylinder', centerXy: [-5, -0.5], radius: 1.1, zMin: 0, zMax: 9, label: 'Pylon 2' },
  { id: 'obs-3', kind: 'cylinder', centerXy: [5, 0], radius: 1.1, zMin: 0, zMax: 9, label: 'Pylon 3' },
  { id: 'obs-4', kind: 'cylinder', centerXy: [15.5, 1.5], radius: 1.0, zMin: 0, zMax: 9, label: 'Pylon 4' },
  { id: 'obs-5', kind: 'cylinder', centerXy: [2, -13.5], radius: 1.2, zMin: 0, zMax: 9, label: 'Return Pylon' },
];

const STEP_WAYPOINTS: Waypoint[] = [
  { id: 'st-1', position: [-10, 0, 2.5] },
  { id: 'st-2', position: [10, 0, 6.5] },
  { id: 'st-3', position: [10, 10, 3.0] },
  { id: 'st-4', position: [-10, 10, 6.0] },
];

const ALPINE_FIG8_WAYPOINTS: Waypoint[] = [
  { id: 'af-1', position: [0, 0, 36] },
  { id: 'af-2', position: [55, 38, 44] },
  { id: 'af-3', position: [92, 0, 38] },
  { id: 'af-4', position: [55, -38, 30] },
  { id: 'af-5', position: [0, 0, 34] },
  { id: 'af-6', position: [-55, 38, 46] },
  { id: 'af-7', position: [-92, 0, 40] },
  { id: 'af-8', position: [-55, -38, 28] },
];

const ALPINE_RIDGE_WAYPOINTS: Waypoint[] = [
  { id: 'ar-1', position: [-65, -40, 26] },
  { id: 'ar-2', position: [0, -48, 34] },
  { id: 'ar-3', position: [68, -22, 52] },
  { id: 'ar-4', position: [58, 42, 58] },
  { id: 'ar-5', position: [-15, 52, 42] },
  { id: 'ar-6', position: [-72, 18, 32] },
];

export const PRESET_MISSIONS: readonly MissionPlan[] = [
  {
    id: 'race_5gate',
    name: '6-Gate Air Race Loop',
    scene: 'race_arena',
    closedLoop: true,
    useAStar: true,
    vMax: 11.5,
    aMax: 11.0,
    waypoints: RACE_WAYPOINTS,
    obstacles: RACE_OBSTACLES,
    gates: makeGatesFromLoop(RACE_WAYPOINTS),
  },
  {
    id: 'pylon_slalom',
    name: 'Pylon Slalom (A* / MPPI)',
    scene: 'race_arena',
    closedLoop: true,
    useAStar: true,
    vMax: 9.5,
    aMax: 10.0,
    waypoints: SLALOM_WAYPOINTS,
    obstacles: SLALOM_OBSTACLES,
    gates: [
      { id: 'sl-gate-1', center: [-20, -6, 3.2], yawRad: 0.65, widthM: 4.5, heightM: 3.5 },
      { id: 'sl-gate-2', center: [21, -2, 3.4], yawRad: -1.8, widthM: 4.5, heightM: 3.5 },
    ],
  },
  {
    id: 'step_response',
    name: 'Step & Altitude Box',
    scene: 'race_arena',
    closedLoop: true,
    useAStar: false,
    vMax: 8.0,
    aMax: 9.0,
    waypoints: STEP_WAYPOINTS,
    obstacles: [],
    gates: [],
  },
  {
    id: 'alpine_fig8',
    name: 'Alpine Canyon Figure-8',
    scene: 'alpine_valley',
    closedLoop: true,
    useAStar: false,
    vMax: 17.5,
    aMax: 12.0,
    waypoints: ALPINE_FIG8_WAYPOINTS,
    obstacles: [],
    gates: ALPINE_FIG8_WAYPOINTS.filter((_, i) => i % 2 === 1).map((wp, idx) => ({
      id: `ring-${idx + 1}`,
      center: wp.position,
      yawRad: idx % 2 === 0 ? 0.5 : -0.5,
      widthM: 12,
      heightM: 12,
    })),
  },
  {
    id: 'alpine_ridge',
    name: 'Alpine Ridge Climb (TECS)',
    scene: 'alpine_valley',
    closedLoop: true,
    useAStar: false,
    vMax: 18.0,
    aMax: 10.0,
    waypoints: ALPINE_RIDGE_WAYPOINTS,
    obstacles: [],
    gates: ALPINE_RIDGE_WAYPOINTS.map((wp, idx) => {
      const next = ALPINE_RIDGE_WAYPOINTS[(idx + 1) % ALPINE_RIDGE_WAYPOINTS.length]!.position;
      return {
        id: `ridge-ring-${idx + 1}`,
        center: wp.position,
        yawRad: Math.atan2(next[1] - wp.position[1], next[0] - wp.position[0]),
        widthM: 12,
        heightM: 12,
      };
    }),
  },
];

export function cloneMission(m: MissionPlan): MissionPlan {
  return {
    ...m,
    waypoints: m.waypoints.map((w) => ({ id: w.id, position: [w.position[0], w.position[1], w.position[2]] })),
    obstacles: m.obstacles.map((o) => ({
      ...o,
      centerXy: [o.centerXy[0], o.centerXy[1]],
    })),
    gates: m.gates.map((g) => ({ ...g, center: [g.center[0], g.center[1], g.center[2]] })),
  };
}

export function defaultMissionForVehicle(vehicleId: VehicleId): MissionPlan {
  const id = vehicleId === 'ak_q5_mk1' ? 'race_5gate' : 'alpine_fig8';
  return cloneMission(PRESET_MISSIONS.find((m) => m.id === id) ?? PRESET_MISSIONS[0]!);
}
