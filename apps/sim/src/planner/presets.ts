import type { VehicleId } from '../airframes/specs';
import { clamp } from '../math/vec3';
import { MinSnapTrajectory } from './minSnap';
import type { GateSpec, MissionPlan, Obstacle, Waypoint } from './types';

function makeOrientedGatesFromLoop(
  waypoints: readonly Waypoint[],
  limits: { vMax: number; aMax: number },
  widthM = 4.6,
  heightM = 3.6,
): GateSpec[] {
  const traj = MinSnapTrajectory.build(
    waypoints.map((w) => w.position),
    limits,
    true,
  );
  return waypoints.map((wp, i) => {
    const ref = traj.flatReference(traj.cumTimes[i]!, true);
    const v = ref.velocity;
    const a = ref.acceleration;
    const yawRad = Math.atan2(v[1], v[0]);
    const horiz = Math.hypot(v[0], v[1]);
    const pitchRad = clamp(Math.atan2(v[2], horiz), -0.42, 0.38);
    // Horizontal right vector for heading yawRad (ENU)
    const rx = Math.sin(yawRad);
    const ry = -Math.cos(yawRad);
    const aLat = a[0] * rx + a[1] * ry;
    // Right turn (aLat > 0) dips right edge down -> negative rollRad in Three.js YXZ order
    const rollRad = clamp(-Math.atan2(aLat, 9.81 + a[2]), -0.46, 0.46);
    return {
      id: `gate-${i + 1}`,
      center: [wp.position[0], wp.position[1], wp.position[2]],
      yawRad,
      pitchRad,
      rollRad,
      widthM,
      heightM,
    };
  });
}

// 1. Airfield & Canyon 12-Gate 3D Figure-8 Circuit:
//    Runway skim (2.9 m AGL) -> ATC Tower climb -> High Ridge Crest (15.8 m AGL) ->
//    3D Figure-8 overpass (11.1 m above lower deck) -> plunging glacial lake dive (-17°) ->
//    banked lake skim hairpin (4.1 m over water) -> 6-pylon technical S-bend slalom chicane.
const AIRFIELD_RACE_LIMITS = { vMax: 14.0, aMax: 13.5 };

const AIRFIELD_RACE_WPS: Waypoint[] = [
  { id: 'wp-1', position: [-13, -22, 5.5] },  // Runway Start/Finish Skim (2.9 m AGL)
  { id: 'wp-2', position: [-13, 6, 5.6] },    // Hangar Straightaway Dash (3.0 m AGL)
  { id: 'wp-3', position: [-2, 26, 12.2] },   // ATC Tower Pitch-Up Climb (9.6 m AGL)
  { id: 'wp-4', position: [16, 28, 18.4] },   // High Ridge Crest Overlook (15.8 m AGL)
  { id: 'wp-5', position: [26, 10, 17.2] },   // Figure-8 High Overpass (14.6 m AGL)
  { id: 'wp-6', position: [54, -12, 16.4] },  // Canyon Dive Entry (13.6 m AGL, clears East Mast)
  { id: 'wp-7', position: [76, -1, 8.8] },    // Plunging Lake Dive Gate (7.7 m over water)
  { id: 'wp-8', position: [78, 22, 5.2] },    // Glacial Lake Skim Hairpin (4.1 m over water)
  { id: 'wp-9', position: [48, 14, 5.7] },    // Canyon Exit Bank (3.0 m AGL)
  { id: 'wp-10', position: [32, -10, 5.6] },  // 3D Underpass & S-Bend Apex (3.0 m AGL)
  { id: 'wp-11', position: [14, 0, 5.6] },    // Technical Chicane Whip (3.0 m AGL)
  { id: 'wp-12', position: [0, -32, 5.8] },   // Final Hairpin Dogleg -> Runway (3.2 m AGL)
];

const AIRFIELD_RACE_PYLONS: Obstacle[] = [
  { id: 'pylon-1', kind: 'cylinder', centerXy: [47.6, 6.2], radius: 0.7, zMin: 2.6, zMax: 10.2, label: 'Chicane Pylon 1' },
  { id: 'pylon-2', kind: 'cylinder', centerXy: [43.4, -5.2], radius: 0.7, zMin: 2.6, zMax: 10.2, label: 'Chicane Pylon 2' },
  { id: 'pylon-3', kind: 'cylinder', centerXy: [24.0, -9.2], radius: 0.7, zMin: 2.6, zMax: 10.2, label: 'Underpass Apex' },
  { id: 'pylon-4', kind: 'cylinder', centerXy: [17.5, 2.3], radius: 0.7, zMin: 2.6, zMax: 10.2, label: 'Slalom Apex 4' },
  { id: 'pylon-5', kind: 'cylinder', centerXy: [10.6, -15.6], radius: 0.7, zMin: 2.6, zMax: 10.2, label: 'Slalom Gate Pylon' },
  { id: 'pylon-6', kind: 'cylinder', centerXy: [-8.6, -31.8], radius: 0.7, zMin: 2.6, zMax: 10.2, label: 'Runway Hairpin Pylon' },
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
  { id: 'lf-3', position: [158, 26, 31] },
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
    name: 'Airfield & Canyon 12-Gate Circuit',
    scene: 'open_world',
    closedLoop: true,
    useAStar: true,
    vMax: AIRFIELD_RACE_LIMITS.vMax,
    aMax: AIRFIELD_RACE_LIMITS.aMax,
    waypoints: AIRFIELD_RACE_WPS,
    obstacles: AIRFIELD_RACE_PYLONS,
    gates: makeOrientedGatesFromLoop(AIRFIELD_RACE_WPS, AIRFIELD_RACE_LIMITS),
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
