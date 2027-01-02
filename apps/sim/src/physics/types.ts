import type { Quat, Vec3 } from '../math/vec3';

export interface SimState {
  t: number;
  position: Vec3; // World ENU (m)
  velocity: Vec3; // World ENU ground velocity (m/s)
  quat: Quat; // [w, x, y, z] body -> world ENU
  omega: Vec3; // Body angular rates [p, q, r] (rad/s) in body frame (FLU for quad, FRD for wing)
  /** Multirotor: per-motor thrust [0..1] (length 4); Fixed-wing: per-motor thrust [0..1] (length 1 or 2). */
  motorOutputs: number[];
  /** Fixed-wing elevon deflections [leftRad, rightRad] (positive = trailing edge up). */
  elevonsRad: [number, number];
  /** Battery state-of-charge [0..1] & pack voltage (V). */
  batterySoc: number;
  batteryVoltage: number;
  /** Airspeed (m/s), angle of attack (rad), sideslip (rad) — populated for all vehicles. */
  airspeed: number;
  alphaRad: number;
  betaRad: number;
  stalled: boolean;
  crashed: boolean;
  /** Current world wind vector (m/s, ENU). */
  windEnu: Vec3;
}

/** Body-frame wrench command (SI: Newtons and N*m). */
export interface Wrench {
  forceBody: Vec3;
  momentBody: Vec3;
}

/**
 * Live 3D force vectors (in world ENU) for X-Ray Physics visualization.
 */
export interface PhysicsVectors {
  /** Quad: per-rotor world thrust vectors + saturation fraction [0..1]. */
  rotorThrusts?: {
    originEnu: Vec3;
    vectorEnu: Vec3;
    saturation: number;
  }[];
  /** Wing: aero & propulsion forces in world ENU. */
  liftEnu?: Vec3;
  dragEnu?: Vec3;
  thrustEnu?: Vec3;
  relWindEnu?: Vec3;
}

export interface RealismConfig {
  /** Steady wind speed (m/s) along windDirDeg. */
  windSpeedMps: number;
  /** Wind direction (deg, direction wind blows TO in ENU). */
  windDirDeg: number;
  /** Turbulence / gust intensity (m/s RMS). */
  gustIntensityMps: number;
  /** Multiplier on motor lag time constant (1.0 = nominal). */
  motorLagScale: number;
  /** Simulated IMU / control feedback delay in milliseconds (0..40 ms). */
  imuDelayMs: number;
  /** Optional single-motor power loss: -1 = none, 0..3 = motor index degraded to 35% thrust. */
  failedMotorIndex: number;
  /** Enable/disable single-wing reaction torque & prop wash for experimentation. */
  enableTorqueRoll: boolean;
  enablePropWash: boolean;
}

export const DEFAULT_REALISM: RealismConfig = {
  windSpeedMps: 0.0,
  windDirDeg: 45.0,
  gustIntensityMps: 0.0,
  motorLagScale: 1.0,
  imuDelayMs: 0.0,
  failedMotorIndex: -1,
  enableTorqueRoll: true,
  enablePropWash: true,
};

export interface TerrainHeightFn {
  (xEnu: number, yEnu: number): number;
}
