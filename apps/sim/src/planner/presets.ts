import type { VehicleId } from '../airframes/specs';
import type { GateSpec, MissionPlan, Obstacle, Waypoint } from './types';

function makeGatesFromLoop(waypoints: readonly Waypoint[], widthM = 4.6, heightM = 3.6): GateSpec[] {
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
      widthM,
      heightM,
    });
  }
  return gates;
}

// 1. Airfield FPV Race Loop (sits cleanly on the flat airfield east of the runway, z ~ 5.5-7 m)
const AIRFIELD_RACE_WPS: Waypoint[] = [
  { id: 'wp-1', position: [6, -24, 5.4] },
  { id: 'wp-2', position: [28, -14, 6.2] },
  { id: 'wp-3', position: [34, 10, 7.0] },
  { id: 'wp-4', position: [14, 24, 5.8] },
  { id: 'wp-5', position: [-4, 12, 6.4] },
  { id: 'wp-6', position: [-2, -12, 5.4] },
];

const AIRFIELD_RACE_PYLONS: Obstacle[] = [
  { id: 'pylon-1', kind: 'cylinder', centerXy: [20, 14], radius: 0.75, zMin: 2.6, zMax: 11, label: 'Slalom Pylon A' },
  { id: 'pylon-2', kind: 'cylinder', centerXy: [18, -18], radius: 0.75, zMin: 2.6, zMax: 11, label: 'Apex Pylon' },
];

// 2. Northwest Obstacle Yard Gauntlet (weaves right between concrete blocks & silos!)
const YARD_GAUNTLET_WPS: Waypoint[] = [
  { id: 'yg-1', position: [-54, 34, 7.2] },
  { id: 'yg-2', position: [-65, 52, 8.0] },
  { id: 'yg-3', position: [-82, 68, 9.0] },
  { id: 'yg-4', position: [-98, 52, 8.0] },
  { id: 'yg-5', position: [-84, 34, 7.4] },
];

// 3. Glacial Canyon Lake Figure-8 (low, fast, scenic wing carving over the shimmering lake & spire!)
const LAKE_FIG8_WPS: Waypoint[] = [
  { id: 'lf-1', position: [74, 18, 17] },
  { id: 'lf-2', position: [108, 58, 22] },
  { id: 'lf-3', position: [158, 26, 20] },
  { id: 'lf-4', position: [132, -26, 16] },
  { id: 'lf-5', position: [86, 10, 18] },
  { id: 'lf-6', position: [42, 46, 24] },
  { id: 'lf-7', position: [2, 16, 19] },
  { id: 'lf-8', position: [34, -28, 16] },
];

// 4. Cross-Valley Free-Roam Expedition (spans 280+ m: Airfield -> Yard -> North Ridge -> Lake!)
const CROSS_VALLEY_WPS: Waypoint[] = [
  { id: 'cv-1', position: [0, -24, 7.5] },
  { id: 'cv-2', position: [-42, 26, 12] },
  { id: 'cv-3', position: [-80, 56, 14] },
  { id: 'cv-4', position: [-10, 92, 28] },
  { id: 'cv-5', position: [96, 54, 24] },
  { id: 'cv-6', position: [132, -14, 17] },
  { id: 'cv-7', position: [48, -32, 12] },
];

// 5. Airfield Step & Flip Lab (hover-to-hover step response right over the runway)
const STEP_LAB_WPS: Waypoint[] = [
  { id: 'st-1', position: [-14, -26, 5.5] },
  { id: 'st-2', position: [-14, -4, 9.5] },
  { id: 'st-3', position: [4, -4, 5.5] },
  { id: 'st-4', position: [4, -26, 8.5] },
];

export const PRESET_MISSIONS: readonly MissionPlan[] = [
  {
    id: 'airfield_race',
    name: 'Airfield 6-Gate Race',
    scene: 'open_world',
    closedLoop: true,
    useAStar: true,
    vMax: 11.5,
    aMax: 11.5,
    waypoints: AIRFIELD_RACE_WPS,
    obstacles: AIRFIELD_RACE_PYLONS,
    gates: makeGatesFromLoop(AIRFIELD_RACE_WPS),
  },
  {
    id: 'yard_gauntlet',
    name: 'Obstacle Yard Gauntlet (A* / MPPI)',
    scene: 'open_world',
    closedLoop: true,
    useAStar: true,
    vMax: 9.5,
    aMax: 10.5,
    waypoints: YARD_GAUNTLET_WPS,
    obstacles: [],
    gates: [
      { id: 'yg-g1', center: [-54, 34, 7.2], yawRad: 2.2, widthM: 5.0, heightM: 3.8 },
      { id: 'yg-g2', center: [-98, 52, 8.0], yawRad: -1.1, widthM: 5.0, heightM: 3.8 },
    ],
  },
  {
    id: 'lake_fig8',
    name: 'Glacial Lake Canyon Figure-8',
    scene: 'open_world',
    closedLoop: true,
    useAStar: true,
    vMax: 18.0,
    aMax: 12.0,
    waypoints: LAKE_FIG8_WPS,
    obstacles: [],
    gates: LAKE_FIG8_WPS.filter((_, i) => i % 2 === 1).map((wp, idx) => ({
      id: `lake-ring-${idx + 1}`,
      center: wp.position,
      yawRad: idx % 2 === 0 ? 0.5 : -0.5,
      widthM: 12,
      heightM: 12,
    })),
  },
  {
    id: 'cross_valley',
    name: 'Cross-Valley Expedition (300 m)',
    scene: 'open_world',
    closedLoop: true,
    useAStar: true,
    vMax: 15.0,
    aMax: 12.0,
    waypoints: CROSS_VALLEY_WPS,
    obstacles: [],
    gates: [],
  },
  {
    id: 'step_lab',
    name: 'Runway Step & Flip Lab',
    scene: 'open_world',
    closedLoop: true,
    useAStar: false,
    vMax: 8.5,
    aMax: 9.5,
    waypoints: STEP_LAB_WPS,
    obstacles: [],
    gates: [],
  },
];

export function cloneMission(m: MissionPlan): MissionPlan {
  return {
    ...m,
    waypoints: m.waypoints.map((w) => ({ id: w.id, position: [w.position[0], w.position[1], w.position[2]] })),
    obstacles: m.obstacles.map((o) =>
      o.kind === 'cylinder'
        ? { ...o, centerXy: [o.centerXy[0], o.centerXy[1]] }
        : { ...o, center: [o.center[0], o.center[1], o.center[2]], halfSize: [o.halfSize[0], o.halfSize[1], o.halfSize[2]] },
    ),
    gates: m.gates.map((g) => ({ ...g, center: [g.center[0], g.center[1], g.center[2]] })),
    goalBeacon: m.goalBeacon ? [m.goalBeacon[0], m.goalBeacon[1], m.goalBeacon[2]] : null,
  };
}

export function defaultMissionForVehicle(vehicleId: VehicleId): MissionPlan {
  const id = vehicleId === 'ak_q5_mk1' ? 'airfield_race' : 'lake_fig8';
  return cloneMission(PRESET_MISSIONS.find((m) => m.id === id) ?? PRESET_MISSIONS[0]!);
}
