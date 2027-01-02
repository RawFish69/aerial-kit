import type { FixedWingSpec, MultirotorSpec } from '../airframes/specs';
import {
  clamp,
  DEG2RAD,
  hudAngles,
  mat3TMulVec,
  quatToRotMat,
  v3Add,
  v3Norm,
  v3Sub,
  yawOfQuat,
  type Vec3,
} from '../math/vec3';
import { attitudeError, limitTilt, rotationFromThrustAndYaw } from './cascade';
import type { ControllerContext, ControllerOutput, FlightController, GainDef } from './types';

const G = 9.81;

function applyExpo(x: number, expo: number): number {
  const e = clamp(expo, 0, 0.85);
  return (1 - e) * x + e * x * x * x;
}

const QUAD_MANUAL_GAINS: readonly GainDef[] = [
  { key: 'k_att', label: 'Attitude k_att', unit: 'rad/s', min: 2, max: 18, step: 0.5, defaultValue: 8.0 },
  { key: 'k_rate', label: 'Rate k_rate', unit: 'rad/s', min: 6, max: 40, step: 0.5, defaultValue: 22.0 },
  { key: 'max_angle_deg', label: 'Max Angle', unit: 'deg', min: 20, max: 70, step: 1, defaultValue: 50 },
  { key: 'acro_rate_deg_s', label: 'Acro Max Rate', unit: 'deg/s', min: 150, max: 900, step: 10, defaultValue: 520 },
  { key: 'yaw_rate_deg_s', label: 'Yaw Rate', unit: 'deg/s', min: 90, max: 600, step: 10, defaultValue: 280 },
  { key: 'expo', label: 'Stick Expo', min: 0, max: 0.75, step: 0.05, defaultValue: 0.25 },
];

/**
 * Pilot-facing multirotor manual modes (`angle`, `acro`, `velocity`).
 * Direct port of `aerial_kit/controllers/multirotor_manual.py`.
 */
export class MultirotorManualController implements FlightController {
  readonly id: 'quad_manual_angle' | 'quad_manual_acro' | 'quad_manual_velocity';
  readonly name: string;
  readonly shortName: string;
  readonly kind = 'multirotor' as const;
  readonly isManual = true;
  readonly summary: string;
  readonly gains = QUAD_MANUAL_GAINS;
  private readonly mode: 'angle' | 'acro' | 'velocity';
  private holdYawRad: number | null = null;

  constructor(mode: 'angle' | 'acro' | 'velocity') {
    this.mode = mode;
    if (mode === 'angle') {
      this.id = 'quad_manual_angle';
      this.name = 'Manual — Angle (Self-Level)';
      this.shortName = 'Manual Angle';
      this.summary = 'Self-leveling tilt angle + center-stick altitude hold. Great for keyboard and casual flight.';
    } else if (mode === 'acro') {
      this.id = 'quad_manual_acro';
      this.name = 'Manual — Acro (Rate)';
      this.shortName = 'Manual Acro';
      this.summary = 'Pure FPV body-rate control with direct collective throttle. Best with a USB RC transmitter or gamepad.';
    } else {
      this.id = 'quad_manual_velocity';
      this.name = 'Manual — Velocity (Pos Assist)';
      this.shortName = 'Manual Velocity';
      this.summary = 'Heading-frame velocity commands with automatic braking when sticks are centered.';
    }
  }

  reset(): void {
    this.holdYawRad = null;
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as MultirotorSpec;
    const { state, sticks, gains } = ctx;

    const kAtt = gains.k_att ?? 8.0;
    const kRate = gains.k_rate ?? 22.0;
    const maxAngle = (gains.max_angle_deg ?? 50) * DEG2RAD;
    const acroRate = (gains.acro_rate_deg_s ?? 520) * DEG2RAD;
    const yawRateMax = (gains.yaw_rate_deg_s ?? 280) * DEG2RAD;
    const expo = gains.expo ?? 0.25;

    const rollIn = applyExpo(clamp(sticks.roll, -1, 1), expo);
    const pitchIn = applyExpo(clamp(sticks.pitch, -1, 1), expo);
    const yawIn = applyExpo(clamp(sticks.yaw, -1, 1), expo);
    const thrIn = clamp(sticks.throttle, 0, 1);

    const R = quatToRotMat(state.quat);
    const [Ix, Iy, Iz] = spec.inertiaKgM2;
    const maxColl = 4 * spec.maxThrustPerMotorN;
    const hoverT = spec.massKg * G;

    if (this.mode === 'acro') {
      // FLU: +X fwd (roll right = +p), +Y left (pitch fwd/nose down = +q), +Z up (yaw CW/right = -r)
      const omegaDes: Vec3 = [
        rollIn * acroRate,
        pitchIn * acroRate,
        -yawIn * yawRateMax,
      ];
      // Hover at 0.5 throttle using gentle curve
      const collective =
        thrIn <= 0.5
          ? (thrIn / 0.5) * hoverT
          : hoverT + ((thrIn - 0.5) / 0.5) * (maxColl - hoverT);
      const momentBody: Vec3 = [
        Ix * kRate * (omegaDes[0] - state.omega[0]),
        Iy * kRate * (omegaDes[1] - state.omega[1]),
        Iz * kRate * (omegaDes[2] - state.omega[2]),
      ];
      return {
        wrench: { forceBody: [0, 0, clamp(collective, 0, maxColl)], momentBody },
        solveMs: performance.now() - t0,
      };
    }

    const curYaw = yawOfQuat(state.quat);
    if (this.holdYawRad === null || Math.abs(yawIn) > 0.03) {
      this.holdYawRad = curYaw;
    }
    const yawRateCmd = -yawIn * yawRateMax;

    if (this.mode === 'angle') {
      // Vertical-speed hold centered at throttle = 0.5
      const vzDes = (thrIn - 0.5) * 2 * spec.defaults.maxClimbMps;
      const azCmd = clamp(2.8 * (vzDes - state.velocity[2]), -0.8 * G, 1.8 * G);
      const tz = Math.max(0.2 * hoverT, spec.massKg * (G + azCmd));

      // Desired tilt in heading frame: pitchIn > 0 tilts forward, rollIn > 0 tilts right
      const fwdTilt = Math.tan(pitchIn * maxAngle);
      const rightTilt = Math.tan(rollIn * maxAngle);
      const ch = Math.cos(curYaw);
      const sh = Math.sin(curYaw);
      // Heading forward = (ch, sh), heading right = (sh, -ch)
      const tx = tz * (fwdTilt * ch + rightTilt * sh);
      const ty = tz * (fwdTilt * sh - rightTilt * ch);
      const thrustW = limitTilt([tx, ty, tz], maxAngle);
      const Rd = rotationFromThrustAndYaw(thrustW, this.holdYawRad);
      const collective = clamp(mat3TMulVec(R, thrustW)[2], 0, maxColl);
      const eR = attitudeError(R, Rd);
      const omegaDes: Vec3 = [-kAtt * eR[0], -kAtt * eR[1], -kAtt * eR[2] + yawRateCmd];
      const momentBody: Vec3 = [
        Ix * kRate * (omegaDes[0] - state.omega[0]),
        Iy * kRate * (omegaDes[1] - state.omega[1]),
        Iz * kRate * (omegaDes[2] - state.omega[2]),
      ];
      return {
        wrench: { forceBody: [0, 0, collective], momentBody },
        solveMs: performance.now() - t0,
      };
    }

    // Velocity mode (heading-frame velocity commands, centered sticks brake cleanly)
    const ch = Math.cos(curYaw);
    const sh = Math.sin(curYaw);
    const vFwd = pitchIn * spec.defaults.maxSpeedMps * 0.7;
    const vRight = rollIn * spec.defaults.maxSpeedMps * 0.7;
    const vzDes = (thrIn - 0.5) * 2 * spec.defaults.maxClimbMps * 0.8;
    const vDes: Vec3 = [
      vFwd * ch + vRight * sh,
      vFwd * sh - vRight * ch,
      vzDes,
    ];
    const vErr = v3Sub(vDes, state.velocity);
    let accCmd: Vec3 = [2.6 * vErr[0], 2.6 * vErr[1], 3.0 * vErr[2]];
    const aMag = v3Norm(accCmd);
    if (aMag > spec.defaults.maxAccelMps2) {
      const s = spec.defaults.maxAccelMps2 / aMag;
      accCmd = [accCmd[0] * s, accCmd[1] * s, accCmd[2] * s];
    }
    const thrustW = limitTilt(
      [spec.massKg * accCmd[0], spec.massKg * accCmd[1], spec.massKg * (G + accCmd[2])],
      maxAngle,
    );
    const Rd = rotationFromThrustAndYaw(thrustW, this.holdYawRad);
    const collective = clamp(mat3TMulVec(R, thrustW)[2], 0, maxColl);
    const eR = attitudeError(R, Rd);
    const omegaDes: Vec3 = [-kAtt * eR[0], -kAtt * eR[1], -kAtt * eR[2] + yawRateCmd];
    const momentBody: Vec3 = [
      Ix * kRate * (omegaDes[0] - state.omega[0]),
      Iy * kRate * (omegaDes[1] - state.omega[1]),
      Iz * kRate * (omegaDes[2] - state.omega[2]),
    ];
    return {
      wrench: { forceBody: [0, 0, collective], momentBody },
      solveMs: performance.now() - t0,
    };
  }
}

const WING_MANUAL_GAINS: readonly GainDef[] = [
  { key: 'roll_throw', label: 'Roll Throw', min: 0.2, max: 1.0, step: 0.05, defaultValue: 0.75 },
  { key: 'pitch_throw', label: 'Pitch Throw', min: 0.2, max: 1.0, step: 0.05, defaultValue: 0.75 },
  { key: 'diff_yaw', label: 'Diff-Thrust Yaw (Twin)', min: 0, max: 0.08, step: 0.005, defaultValue: 0.03 },
  { key: 'expo', label: 'Stick Expo', min: 0, max: 0.75, step: 0.05, defaultValue: 0.25 },
];

const WING_STABILIZE_GAINS: readonly GainDef[] = [
  { key: 'max_bank_deg', label: 'Max Bank', unit: 'deg', min: 20, max: 75, step: 1, defaultValue: 55 },
  { key: 'max_pitch_deg', label: 'Max Pitch', unit: 'deg', min: 15, max: 50, step: 1, defaultValue: 32 },
  { key: 'kp_roll', label: 'Roll Kp', min: 0.1, max: 1.5, step: 0.05, defaultValue: 0.55 },
  { key: 'kd_roll', label: 'Roll Kd', min: 0.01, max: 0.4, step: 0.01, defaultValue: 0.09 },
  { key: 'kp_pitch', label: 'Pitch Kp', min: 0.1, max: 1.5, step: 0.05, defaultValue: 0.65 },
  { key: 'kd_pitch', label: 'Pitch Kd', min: 0.01, max: 0.4, step: 0.01, defaultValue: 0.11 },
  { key: 'diff_yaw', label: 'Diff-Thrust Yaw (Twin)', min: 0, max: 0.08, step: 0.005, defaultValue: 0.025 },
];

/** Fixed-wing manual elevon mix & self-leveling stabilize controller. */
export class FixedWingManualController implements FlightController {
  readonly id: 'wing_manual' | 'wing_stabilize';
  readonly name: string;
  readonly shortName: string;
  readonly kind = 'fixed_wing' as const;
  readonly isManual = true;
  readonly summary: string;
  readonly gains: readonly GainDef[];
  private readonly mode: 'manual' | 'stabilize';

  constructor(mode: 'manual' | 'stabilize') {
    this.mode = mode;
    if (mode === 'manual') {
      this.id = 'wing_manual';
      this.name = 'Manual — Direct Elevons';
      this.shortName = 'Manual';
      this.summary = 'Direct stick-to-elevon mixing and throttle (plus differential thrust yaw on AK W2 Mk1).';
      this.gains = WING_MANUAL_GAINS;
    } else {
      this.id = 'wing_stabilize';
      this.name = 'Stabilize — Bank/Pitch Hold';
      this.shortName = 'Stabilize';
      this.summary = 'Self-leveling bank & pitch envelope with rate damping and stall pitch guard.';
      this.gains = WING_STABILIZE_GAINS;
    }
  }

  reset(): void {
    // Stateless
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as FixedWingSpec;
    const { state, sticks, gains } = ctx;

    const totalMaxT = spec.propulsion.motors.length * spec.propulsion.maxThrustPerMotorN;
    const thrCmd = clamp(sticks.throttle, 0, 1) * totalMaxT;
    const diffYawGain = gains.diff_yaw ?? 0.025;
    const yawMoment = clamp(sticks.yaw, -1, 1) * diffYawGain;

    if (this.mode === 'manual') {
      const expo = gains.expo ?? 0.25;
      const rollThrow = (gains.roll_throw ?? 0.75) * spec.elevons.maxDeflectionRad;
      const pitchThrow = (gains.pitch_throw ?? 0.75) * spec.elevons.maxDeflectionRad;
      const rollCmd = applyExpo(clamp(sticks.roll, -1, 1), expo) * rollThrow;
      // Pitch stick forward (+1) = nose down = negative elevon deflection
      const pitchCmd = -applyExpo(clamp(sticks.pitch, -1, 1), expo) * pitchThrow;
      return {
        wrench: { forceBody: [thrCmd, 0, 0], momentBody: [rollCmd, pitchCmd, yawMoment] },
        solveMs: performance.now() - t0,
      };
    }

    // Stabilize mode
    const maxBank = (gains.max_bank_deg ?? 55) * DEG2RAD;
    const maxPitch = (gains.max_pitch_deg ?? 32) * DEG2RAD;
    const kpRoll = gains.kp_roll ?? 0.55;
    const kdRoll = gains.kd_roll ?? 0.09;
    const kpPitch = gains.kp_pitch ?? 0.65;
    const kdPitch = gains.kd_pitch ?? 0.11;

    const { roll, pitch } = hudAngles(state.quat, 'frd');
    const bankDes = clamp(sticks.roll, -1, 1) * maxBank;
    // Pitch stick pull back (-1) = nose up (+pitch)
    let pitchDes = -clamp(sticks.pitch, -1, 1) * maxPitch;
    // Gentle stall guard: prevent commanding nose-up when below min airspeed
    if (state.airspeed < spec.envelope.minAirspeedMps * 1.05 && pitchDes > 0.02) {
      pitchDes = Math.min(pitchDes, -0.05);
    }

    const rollElev = kpRoll * (bankDes - roll) - kdRoll * state.omega[0];
    const pitchElev = kpPitch * (pitchDes - pitch) - kdPitch * state.omega[1];
    const yawDamp = yawMoment - 0.008 * state.omega[2];

    // Visualize desired heading vector slightly ahead
    const R = quatToRotMat(state.quat);
    const fwd: Vec3 = [R[0], R[3], R[6]];
    return {
      wrench: { forceBody: [thrCmd, 0, 0], momentBody: [rollElev, pitchElev, yawDamp] },
      solveMs: performance.now() - t0,
      debug: {
        vectorOriginEnu: state.position,
        vectorTargetEnu: v3Add(state.position, [fwd[0] * 3, fwd[1] * 3, fwd[2] * 3]),
        vectorLabel: 'Nose Vector',
      },
    };
  }
}
