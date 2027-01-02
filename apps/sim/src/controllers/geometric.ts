import type { MultirotorSpec } from '../airframes/specs';
import {
  clamp,
  mat3Mul,
  mat3T,
  mat3TMulVec,
  quatToRotMat,
  v3Add,
  v3Cross,
  v3Dot,
  v3Norm,
  v3Normalize,
  v3Sub,
  yawOfQuat,
  type Vec3,
} from '../math/vec3';
import { attitudeError, rotationFromThrustAndYaw } from './cascade';
import type { ControllerContext, ControllerOutput, FlightController, GainDef } from './types';

const G = 9.81;

const GEOMETRIC_GAINS: readonly GainDef[] = [
  { key: 'omega_pos', label: 'Position ω_pos', unit: 'rad/s', min: 0.8, max: 6.0, step: 0.1, defaultValue: 2.8, description: 'Position natural frequency (scaled by mass)' },
  { key: 'zeta_pos', label: 'Position ζ_pos', min: 0.3, max: 1.6, step: 0.05, defaultValue: 0.9, description: 'Position damping ratio' },
  { key: 'omega_att', label: 'Attitude ω_att', unit: 'rad/s', min: 4.0, max: 24.0, step: 0.5, defaultValue: 13.0, description: 'SO(3) attitude bandwidth (scaled by inertia)' },
  { key: 'zeta_att', label: 'Attitude ζ_att', min: 0.3, max: 1.6, step: 0.05, defaultValue: 0.85, description: 'Attitude damping ratio' },
  { key: 'max_accel', label: 'Max Feedback Accel', unit: 'm/s²', min: 4, max: 28, step: 0.5, defaultValue: 14.0, description: 'Bounds feedback acceleration component' },
  { key: 'jerk_ff', label: 'Differential-Flatness Jerk FF', min: 0, max: 1, step: 1, defaultValue: 1, type: 'toggle', description: 'Compute desired body rates from reference jerk (Mellinger & Kumar)' },
  { key: 'gyro_comp', label: 'Gyroscopic Compensation', min: 0, max: 1, step: 1, defaultValue: 1, type: 'toggle', description: 'Add ω × (J ω) feed-forward to linearize rotational dynamics' },
];

/**
 * Geometric SE(3) tracking controller (Lee, Leok & McClamroch 2010 + Mellinger & Kumar 2011).
 * Direct port of `aerial_kit/controllers/geometric.py`.
 *
 * Recovers cleanly from extreme/inverted attitudes (e.g. 130°-150° flips) and tracks
 * high-curvature trajectories with zero phase lag via jerk differential flatness.
 */
export class GeometricController implements FlightController {
  readonly id = 'quad_geometric' as const;
  readonly name = 'Geometric SE(3)';
  readonly shortName = 'Geometric';
  readonly kind = 'multirotor' as const;
  readonly isManual = false;
  readonly summary = 'Lee et al. SE(3) nonlinear tracking with differential-flatness jerk FF and gyroscopic cancellation.';
  readonly gains = GEOMETRIC_GAINS;

  reset(): void {
    // Stateless SE(3) law
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as MultirotorSpec;
    const { state, ref, gains } = ctx;

    const omPos = gains.omega_pos ?? 2.8;
    const zPos = gains.zeta_pos ?? 0.9;
    const omAtt = gains.omega_att ?? 13.0;
    const zAtt = gains.zeta_att ?? 0.85;
    const maxAccel = gains.max_accel ?? 14.0;
    const useJerkFf = (gains.jerk_ff ?? 1) >= 0.5;
    const useGyro = (gains.gyro_comp ?? 1) >= 0.5;

    const kpPos = omPos * omPos;
    const kvPos = 2 * zPos * omPos;

    // Feedback acceleration (bounded) + trajectory feedforward acceleration
    const ePos = v3Sub(state.position, ref.position);
    const eVel = v3Sub(state.velocity, ref.velocity);
    let aFb: Vec3 = [
      -kpPos * ePos[0] - kvPos * eVel[0],
      -kpPos * ePos[1] - kvPos * eVel[1],
      -kpPos * ePos[2] - kvPos * eVel[2],
    ];
    const fbMag = v3Norm(aFb);
    if (fbMag > maxAccel) {
      const s = maxAccel / fbMag;
      aFb = [aFb[0] * s, aFb[1] * s, aFb[2] * s];
    }

    const aDes: Vec3 = [
      ref.acceleration[0] + aFb[0],
      ref.acceleration[1] + aFb[1],
      ref.acceleration[2] + aFb[2] + G,
    ];
    const fDes: Vec3 = [spec.massKg * aDes[0], spec.massKg * aDes[1], spec.massKg * aDes[2]];
    const fDesNorm = Math.max(0.25, v3Norm(fDes));

    const yawDes = ref.yaw !== null ? ref.yaw : yawOfQuat(state.quat);
    const Rd = rotationFromThrustAndYaw(fDes, yawDes);
    const R = quatToRotMat(state.quat);

    // Collective thrust = fDes . (R e3)
    const bodyZWorld: Vec3 = [R[2], R[5], R[8]];
    const maxColl = 4 * spec.maxThrustPerMotorN;
    const collective = clamp(v3Dot(fDes, bodyZWorld), 0, maxColl);

    // Desired body rates from differential flatness (jerk -> omega_d in desired frame)
    let omegaDesRd: Vec3 = [0, 0, ref.yawRate];
    if (useJerkFf) {
      const b1d: Vec3 = [Rd[0], Rd[3], Rd[6]];
      const b2d: Vec3 = [Rd[1], Rd[4], Rd[7]];
      const b3d: Vec3 = [Rd[2], Rd[5], Rd[8]];
      const accelNorm = fDesNorm / spec.massKg;
      const jerkProj = v3Dot(ref.jerk, b3d);
      const hOmega: Vec3 = [
        (ref.jerk[0] - jerkProj * b3d[0]) / Math.max(0.5, accelNorm),
        (ref.jerk[1] - jerkProj * b3d[1]) / Math.max(0.5, accelNorm),
        (ref.jerk[2] - jerkProj * b3d[2]) / Math.max(0.5, accelNorm),
      ];
      const pDes = -v3Dot(hOmega, b2d);
      const qDes = v3Dot(hOmega, b1d);
      const rDes = ref.yawRate * b3d[2];
      omegaDesRd = [pDes, qDes, rDes];
    }

    // Transport desired rate into current body frame: omega_d_body = R^T Rd omega_d
    const RtRd = mat3Mul(mat3T(R), Rd);
    const omegaDesBody: Vec3 = [
      RtRd[0] * omegaDesRd[0] + RtRd[1] * omegaDesRd[1] + RtRd[2] * omegaDesRd[2],
      RtRd[3] * omegaDesRd[0] + RtRd[4] * omegaDesRd[1] + RtRd[5] * omegaDesRd[2],
      RtRd[6] * omegaDesRd[0] + RtRd[7] * omegaDesRd[1] + RtRd[8] * omegaDesRd[2],
    ];

    const eR = attitudeError(R, Rd);
    const eOmega = v3Sub(state.omega, omegaDesBody);

    const kR = omAtt * omAtt;
    const kOm = 2 * zAtt * omAtt;
    const [Ix, Iy, Iz] = spec.inertiaKgM2;
    const Iom: Vec3 = [Ix * state.omega[0], Iy * state.omega[1], Iz * state.omega[2]];
    const gyro = useGyro ? v3Cross(state.omega, Iom) : ([0, 0, 0] as Vec3);

    const momentBody: Vec3 = [
      Ix * (-kR * eR[0] - kOm * eOmega[0]) + gyro[0],
      Iy * (-kR * eR[1] - kOm * eOmega[1]) + gyro[1],
      Iz * (-kR * eR[2] - kOm * eOmega[2]) + gyro[2],
    ];

    const solveMs = performance.now() - t0;
    const thrustVisScale = 0.14;
    const fDir = v3Normalize(fDes);
    return {
      wrench: { forceBody: [0, 0, collective], momentBody },
      solveMs,
      debug: {
        vectorOriginEnu: state.position,
        vectorTargetEnu: v3Add(state.position, [
          fDir[0] * fDesNorm * thrustVisScale,
          fDir[1] * fDesNorm * thrustVisScale,
          fDir[2] * fDesNorm * thrustVisScale,
        ]),
        vectorLabel: 'SE(3) Force',
      },
    };
  }
}
