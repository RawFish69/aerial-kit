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
}

export interface GateSpec {
  id: string;
  center: Vec3; // ENU center of opening
  yawRad: number; // Direction of travel through gate (ENU, CCW from +X East)
  widthM: number;
  heightM: number;
}

export type Obstacle = CylinderObstacle;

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
  scene: 'race_arena' | 'alpine_valley';
  closedLoop: boolean;
  useAStar: boolean;
  vMax: number;
  aMax: number;
  waypoints: Waypoint[];
  obstacles: Obstacle[];
  gates: GateSpec[];
}
