import type { MultirotorSpec } from '../airframes/specs';
import {
  clamp,
  DEG2RAD,
  mat3Mul,
  mat3T,
  mat3TMulVec,
  quatToRotMat,
  v3Add,
  v3Cross,
  v3Norm,
  v3Normalize,
  v3Sub,
  yawOfQuat,
  type Mat3,
  type Vec3,
} from '../math/vec3';
import type { ControllerContext, ControllerOutput, FlightController, GainDef } from './types';

const G = 9.81;

/**
 * Skew-symmetric attitude error `e_R = 0.5 vee(R_d^T R - R^T R_d)`.
 * Exact port of `aerial_kit/controllers/cascade.py:attitude_error`.
 */
export function attitudeError(R: Mat3, Rd: Mat3): Vec3 {
  const RdTR = mat3Mul(mat3T(Rd), R);
  const RTRd = mat3T(RdTR);
  // E = Rd^T R - R^T Rd (skew-symmetric); vee(E) = [E[2,1], E[0,2], E[1,0]]
  return [
    0.5 * (RdTR[7] - RTRd[7]),
    0.5 * (RdTR[2] - RTRd[2]),
    0.5 * (RdTR[3] - RTRd[3]),
  ];
}

/**
 * Build desired body-FLU rotation matrix from thrust direction `b3` (unit ENU)
 * and desired heading `yawRad` (CCW from +X East).
 * Exact port of `aerial_kit/controllers/cascade.py:rotation_from_thrust_and_yaw`.
 */
export function rotationFromThrustAndYaw(b3In: Vec3, yawRad: number): Mat3 {
  let b3 = v3Normalize(b3In);
  if (v3Norm(b3) < 1e-9) b3 = [0, 0, 1];
  const xc: Vec3 = [Math.cos(yawRad), Math.sin(yawRad), 0];
  let b2 = v3Cross(b3, xc);
  if (v3Norm(b2) < 1e-6) {
    const yc: Vec3 = [-Math.sin(yawRad), Math.cos(yawRad), 0];
    b2 = v3Normalize(v3Cross(b3, yc));
  } else {
    b2 = v3Normalize(b2);
  }
  const b1 = v3Cross(b2, b3);
  return [
    b1[0], b2[0], b3[0],
    b1[1], b2[1], b3[1],
    b1[2], b2[2], b3[2],
  ];
}

/** Clamp tilt angle of a world thrust vector relative to world +Z. */
export function limitTilt(thrustWorld: Vec3, maxTiltRad: number): Vec3 {
  const tz = Math.max(0.15, thrustWorld[2]);
  const horiz = Math.hypot(thrustWorld[0], thrustWorld[1]);
  const maxHoriz = tz * Math.tan(clamp(maxTiltRad, 0.05, 1.48));
  if (horiz <= maxHoriz || horiz < 1e-9) {
    return [thrustWorld[0], thrustWorld[1], tz];
  }
  const s = maxHoriz / horiz;
  return [thrustWorld[0] * s, thrustWorld[1] * s, tz];
}

const CASCADE_GAINS: readonly GainDef[] = [
  { key: 'kp_pos', label: 'Position Kp', unit: '1/s²', min: 0.5, max: 14, step: 0.2, defaultValue: 4.5, description: 'Outer position proportional gain' },
  { key: 'kd_pos', label: 'Velocity Kd', unit: '1/s', min: 0.5, max: 10, step: 0.2, defaultValue: 3.6, description: 'Outer velocity damping gain' },
  { key: 'k_att', label: 'Attitude k_att', unit: 'rad/s', min: 2, max: 20, step: 0.5, defaultValue: 8.5, description: 'Attitude loop bandwidth' },
  { key: 'k_rate', label: 'Rate k_rate', unit: 'rad/s', min: 5, max: 45, step: 0.5, defaultValue: 20.0, description: 'Inner rate loop bandwidth (watch motor lag corner!)' },
  { key: 'max_tilt_deg', label: 'Max Tilt', unit: 'deg', min: 15, max: 75, step: 1, defaultValue: 55, description: 'Maximum thrust-vector tilt limit' },
  { key: 'max_accel', label: 'Max Accel', unit: 'm/s²', min: 3, max: 28, step: 0.5, defaultValue: 14, description: 'Acceleration feedback saturation' },
];

/**
 * 4-stage physical-bandwidth Cascade PID multirotor controller.
 * Direct port of `aerial_kit/controllers/cascade.py`.
 */
export class CascadeController implements FlightController {
  readonly id = 'quad_cascade' as const;
  readonly name = '4-Stage Cascade PID';
  readonly shortName = 'Cascade PID';
  readonly kind = 'multirotor' as const;
  readonly isManual = false;
  readonly summary = 'Classic position -> accel -> tilted thrust -> attitude -> body-rate cascade (small-angle error).';
  readonly gains = CASCADE_GAINS;

  reset(): void {
    // Stateless cascade
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as MultirotorSpec;
    const { state, ref, gains } = ctx;

    const kpPos = gains.kp_pos ?? 4.5;
    const kdPos = gains.kd_pos ?? 3.6;
    const kAtt = gains.k_att ?? 8.5;
    const kRate = gains.k_rate ?? 20.0;
    const maxTiltRad = (gains.max_tilt_deg ?? 55) * DEG2RAD;
    const maxAccel = gains.max_accel ?? 14.0;

    // Stage 1: position + velocity -> acceleration demand
    const posErr = v3Sub(ref.position, state.position);
    const velErr = v3Sub(ref.velocity, state.velocity);
    let accCmd: Vec3 = [
      ref.acceleration[0] + kpPos * posErr[0] + kdPos * velErr[0],
      ref.acceleration[1] + kpPos * posErr[1] + kdPos * velErr[1],
      ref.acceleration[2] + kpPos * posErr[2] + kdPos * velErr[2],
    ];
    const accMag = v3Norm(accCmd);
    if (accMag > maxAccel) {
      const s = maxAccel / accMag;
      accCmd = [accCmd[0] * s, accCmd[1] * s, accCmd[2] * s];
    }

    // Stage 2: acceleration -> tilted thrust vector & desired attitude
    const rawThrust: Vec3 = [
      spec.massKg * accCmd[0],
      spec.massKg * accCmd[1],
      spec.massKg * (accCmd[2] + G),
    ];
    const thrustW = limitTilt(rawThrust, maxTiltRad);
    const maxColl = 4 * spec.maxThrustPerMotorN;
    const yawDes = ref.yaw !== null ? ref.yaw : yawOfQuat(state.quat);
    const Rd = rotationFromThrustAndYaw(thrustW, yawDes);
    const R = quatToRotMat(state.quat);

    // Project desired thrust onto current body +Z axis
    const thrustBody = mat3TMulVec(R, thrustW);
    const collective = clamp(thrustBody[2], 0, maxColl);

    // Stage 3: attitude error -> desired body rates (small-angle form)
    const eR = attitudeError(R, Rd);
    const omegaDes: Vec3 = [-kAtt * eR[0], -kAtt * eR[1], -kAtt * eR[2] + ref.yawRate];

    // Stage 4: rate error -> moment (note: Cascade intentionally omits gyro comp per cascade.py)
    const [Ix, Iy, Iz] = spec.inertiaKgM2;
    const momentBody: Vec3 = [
      Ix * kRate * (omegaDes[0] - state.omega[0]),
      Iy * kRate * (omegaDes[1] - state.omega[1]),
      Iz * kRate * (omegaDes[2] - state.omega[2]),
    ];

    const solveMs = performance.now() - t0;
    const thrustVisScale = 0.14;
    return {
      wrench: { forceBody: [0, 0, collective], momentBody },
      solveMs,
      debug: {
        vectorOriginEnu: state.position,
        vectorTargetEnu: v3Add(state.position, [
          thrustW[0] * thrustVisScale,
          thrustW[1] * thrustVisScale,
          thrustW[2] * thrustVisScale,
        ]),
        vectorLabel: 'Thrust Cmd',
      },
    };
  }
}
