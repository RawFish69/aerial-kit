import type { Vec3 } from '../math/vec3';

export interface Waypoint {
  id: string;
  position: Vec3; // World ENU (m)
}

export interface CylinderObstacle {
  id: string;
  kind: 'cylinder';
  centerXy: [number, number];
  radius: number;
  zMin: number;
  zMax: number;
  label?: string;
  /** True for static map landmarks (towers/trees), false for user-dropped pylons. */
  isLandmark?: boolean;
}

export interface BoxObstacle {
  id: string;
  kind: 'box';
  center: Vec3; // World ENU center (m)
  halfSize: Vec3; // Half-extents [hx, hy, hz] in ENU (m)
  label?: string;
  isLandmark?: boolean;
}

export type Obstacle = CylinderObstacle | BoxObstacle;

export interface GateSpec {
  id: string;
  center: Vec3; // ENU center of opening
  yawRad: number; // Direction of travel through gate (ENU, CCW from +X East)
  pitchRad?: number; // Gate tilt (+ = climbing gate, - = plunging dive gate)
  rollRad?: number; // Gate bank angle around travel axis (+ = left bank, - = right bank)
  widthM: number;
  heightM: number;
}

export interface FlatReference {
  position: Vec3;
  velocity: Vec3;
  acceleration: Vec3;
  jerk: Vec3;
  yaw: number | null;
  yawRate: number;
}

export interface MissionPlan {
  id: string;
  name: string;
  scene: 'open_world';
  closedLoop: boolean;
  useAStar: boolean;
  vMax: number;
  aMax: number;
  waypoints: Waypoint[];
  /** User-placed extra obstacles (merged automatically with static world landmarks). */
  obstacles: Obstacle[];
  gates: GateSpec[];
  /** Active click-to-fly destination beacon (if user right-clicked a point). */
  goalBeacon?: Vec3 | null;
}

/** Exact signed distance to any obstacle (cylinder or axis-aligned box). Negative inside. */
export function obstacleSdf(x: number, y: number, z: number, obs: Obstacle): number {
  if (obs.kind === 'cylinder') {
    const dh = Math.hypot(x - obs.centerXy[0], y - obs.centerXy[1]) - obs.radius;
    const dv = Math.max(obs.zMin - z, z - obs.zMax);
    const outside = Math.hypot(Math.max(dh, 0), Math.max(dv, 0));
    return outside + Math.min(Math.max(dh, dv), 0);
  }
  const qx = Math.abs(x - obs.center[0]) - obs.halfSize[0];
  const qy = Math.abs(y - obs.center[1]) - obs.halfSize[1];
  const qz = Math.abs(z - obs.center[2]) - obs.halfSize[2];
  const outside = Math.hypot(Math.max(qx, 0), Math.max(qy, 0), Math.max(qz, 0));
  return outside + Math.min(Math.max(qx, qy, qz), 0);
}
