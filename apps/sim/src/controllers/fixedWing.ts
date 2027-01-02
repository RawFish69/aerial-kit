import type { FixedWingSpec } from '../airframes/specs';
import { clamp, DEG2RAD, quatToRotMat, type Vec3 } from '../math/vec3';
import type { ControllerContext, ControllerOutput, FlightController, GainDef } from './types';

const G = 9.81;

/**
 * Exact port of `aerial_kit/controllers/fixed_wing.py:body_axis_pitch_bank`.
 * Projects FRD body axes into world ENU to avoid Euler gimbal ambiguity.
 */
export function bodyAxisPitchBank(quat: readonly [number, number, number, number]): {
  pitch: number;
  bank: number;
} {
  const R = quatToRotMat(quat);
  const pitch = Math.asin(clamp(R[6], -1, 1));
  const bank = -Math.asin(clamp(R[7], -1, 1));
  return { pitch, bank };
}

/**
 * Exact port of `aerial_kit/guidance/l1.py:l1_bank_command`.
 */
export function l1BankCommand(
  posXy: readonly [number, number],
  velXy: readonly [number, number],
  targetXy: readonly [number, number],
  airspeedMps: number,
  l1DistanceM: number,
  maxBankRad: number,
): number {
  const dx = targetXy[0] - posXy[0];
  const dy = targetXy[1] - posXy[1];
  const dist = Math.hypot(dx, dy);
  if (dist < 1e-6 || airspeedMps < 1e-3) return 0;

  const spd = Math.hypot(velXy[0], velXy[1]);
  const tx = spd > 1e-3 ? velXy[0] / spd : dx / dist;
  const ty = spd > 1e-3 ? velXy[1] / spd : dy / dist;

  const eta = Math.atan2(tx * dy - ty * dx, tx * dx + ty * dy);
  const aCmd = (2 * airspeedMps * airspeedMps * Math.sin(eta)) / Math.max(l1DistanceM, 1e-3);
  const phiCmd = Math.atan2(-aCmd, G);
  return clamp(phiCmd, -Math.abs(maxBankRad), Math.abs(maxBankRad));
}

/**
 * Exact port of `aerial_kit/guidance/tecs.py:tecs_command`.
 */
export function tecsCommand(
  airspeedMps: number,
  airspeedCmdMps: number,
  altitudeM: number,
  altitudeCmdM: number,
  kpThrottle: number,
  kpPitch: number,
  trimThrottleN: number,
  maxThrustN: number,
  maxPitchRad: number,
): { throttleN: number; pitchRad: number } {
  const kineticErr = (airspeedCmdMps * airspeedCmdMps - airspeedMps * airspeedMps) / (2 * G);
  const potentialErr = altitudeCmdM - altitudeM;
  const energyErr = kineticErr + potentialErr;
  const balanceErr = potentialErr - kineticErr;

  return {
    throttleN: clamp(trimThrottleN + kpThrottle * energyErr, 0, maxThrustN),
    pitchRad: clamp(kpPitch * balanceErr, -maxPitchRad, maxPitchRad),
  };
}

const L1_TECS_GAINS: readonly GainDef[] = [
  { key: 'cruise_airspeed', label: 'Cruise Airspeed', unit: 'm/s', min: 12, max: 26, step: 0.5, defaultValue: 17.5, description: 'Target airspeed for TECS energy loop' },
  { key: 'l1_distance', label: 'L1 Lookahead', unit: 'm', min: 10, max: 70, step: 1, defaultValue: 26, description: 'Shorter = sharper turns; longer = gentler tracking' },
  { key: 'max_bank_deg', label: 'Max Bank Angle', unit: 'deg', min: 20, max: 65, step: 1, defaultValue: 50 },
  { key: 'tecs_kp_thr', label: 'TECS Throttle Kp', unit: 'N/m', min: 0.02, max: 0.6, step: 0.01, defaultValue: 0.18, description: 'Total-energy -> throttle gain' },
  { key: 'tecs_kp_pitch', label: 'TECS Pitch Kp', unit: 'rad/m', min: 0.01, max: 0.25, step: 0.005, defaultValue: 0.075, description: 'Energy-balance -> pitch gain (prevents stalling on climbs)' },
  { key: 'kp_roll', label: 'Roll Attitude Kp', min: 0.15, max: 2.0, step: 0.05, defaultValue: 0.75 },
  { key: 'kd_roll', label: 'Roll Rate Kd', min: 0.02, max: 0.4, step: 0.01, defaultValue: 0.10 },
  { key: 'kp_pitch', label: 'Pitch Attitude Kp', min: 0.2, max: 2.2, step: 0.05, defaultValue: 1.15 },
  { key: 'kd_pitch', label: 'Pitch Rate Kd', min: 0.02, max: 0.4, step: 0.01, defaultValue: 0.12 },
];

/**
 * L1 Lateral + TECS-lite Total Energy + Attitude PID autopilot for flying wings.
 * Port of `aerial_kit/controllers/fixed_wing.py:FixedWingL1TECSController`
 * enhanced with aerodynamic trim-alpha and coordinated-turn lift feed-forward.
 */
export class FixedWingL1TecsController implements FlightController {
  readonly id = 'wing_l1_tecs' as const;
  readonly name = 'L1 + TECS Autopilot';
  readonly shortName = 'L1 + TECS';
  readonly kind = 'fixed_wing' as const;
  readonly isManual = false;
  readonly summary = 'Coupled total-energy (TECS) speed/altitude control + L1 lateral guidance (stall-safe climbs).';
  readonly gains = L1_TECS_GAINS;
  private altInt = 0;

  reset(): void {
    this.altInt = 0;
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as FixedWingSpec;
    const { state, ref, gains, dt } = ctx;

    const totalMaxT = spec.propulsion.motors.length * spec.propulsion.maxThrustPerMotorN;
    const cruiseAirspeed = clamp(
      gains.cruise_airspeed ?? spec.envelope.cruiseAirspeedMps,
      spec.envelope.minAirspeedMps,
      spec.envelope.maxAirspeedMps,
    );
    const l1Dist = gains.l1_distance ?? 26;
    const maxBankRad = (gains.max_bank_deg ?? spec.envelope.maxBankDeg) * DEG2RAD;
    const kpThr = (gains.tecs_kp_thr ?? 0.18) * (totalMaxT / 2.0);
    const kpPitch = gains.tecs_kp_pitch ?? 0.075;
    const kpRoll = gains.kp_roll ?? 0.75;
    const kdRoll = gains.kd_roll ?? 0.10;
    const kpPitchAtt = gains.kp_pitch ?? 1.15;
    const kdPitchAtt = gains.kd_pitch ?? 0.12;

    const target: Vec3 = ctx.evalRefAt ? ctx.evalRefAt(state.t + 1.4).position : ref.position;

    const bankCmd = l1BankCommand(
      [state.position[0], state.position[1]],
      [state.velocity[0], state.velocity[1]],
      [target[0], target[1]],
      Math.max(state.airspeed, 5.0),
      l1Dist,
      maxBankRad,
    );

    const { pitch, bank } = bodyAxisPitchBank(state.quat);

    // Aerodynamic trim AoA needed for level & banked flight: L = m*g / cos(bank)
    const vRef = Math.max(spec.envelope.minAirspeedMps, state.airspeed);
    const qBarS = 0.5 * 1.225 * vRef * vRef * spec.wingAreaM2;
    const loadFactor = 1 / Math.max(0.5, Math.cos(bank));
    const clTrim = (spec.massKg * G * loadFactor) / Math.max(0.2, qBarS);
    const alphaTrim = clamp(
      (clTrim - spec.aero.cl0) / Math.max(0.5, spec.aero.clAlpha),
      0.0,
      spec.aero.alphaStallRad * 0.82,
    );

    // Mild bounded altitude integrator for zero steady-state altitude droop
    this.altInt = clamp(this.altInt + (target[2] - state.position[2]) * dt * 0.35, -3.5, 3.5);

    const { throttleN, pitchRad } = tecsCommand(
      state.airspeed,
      cruiseAirspeed,
      state.position[2],
      target[2] + this.altInt,
      kpThr,
      kpPitch,
      spec.envelope.trimThrottleN * (0.8 + 0.35 * loadFactor),
      totalMaxT,
      16 * DEG2RAD,
    );

    // AoA envelope protection: keep commanded pitch within safe pre-stall margin above current flight-path angle
    const horizSpd = Math.hypot(state.velocity[0], state.velocity[1]);
    const gamma = Math.atan2(state.velocity[2], Math.max(2.0, horizSpd));
    const maxSafePitch = gamma + spec.aero.alphaStallRad * 0.72;
    const pitchDes = clamp(alphaTrim + pitchRad, -18 * DEG2RAD, Math.min(22 * DEG2RAD, maxSafePitch));
    // Elevon pitch trim feed-forward cancels static stability Cm_alpha * alphaTrim
    const elevTrim = clamp(
      -(spec.aero.cm0 + spec.aero.cmAlpha * alphaTrim) / Math.max(0.05, spec.aero.cmDeltaE),
      -0.18,
      0.18,
    );

    const rollElev = kpRoll * (bankCmd - bank) - kdRoll * state.omega[0];
    const pitchElev = elevTrim + kpPitchAtt * (pitchDes - pitch) - kdPitchAtt * state.omega[1];
    const yawDamp = -0.015 * state.omega[2];

    return {
      wrench: { forceBody: [throttleN, 0, 0], momentBody: [rollElev, pitchElev, yawDamp] },
      solveMs: performance.now() - t0,
      debug: {
        vectorOriginEnu: state.position,
        vectorTargetEnu: target,
        vectorLabel: 'L1 Lookahead',
      },
      meta: {
        bankCmdDeg: Math.round((bankCmd * 180) / Math.PI),
        pitchCmdDeg: Math.round((pitchDes * 180) / Math.PI),
      },
    };
  }
}

const NAIVE_PID_GAINS: readonly GainDef[] = [
  { key: 'cruise_airspeed', label: 'Target Airspeed', unit: 'm/s', min: 12, max: 26, step: 0.5, defaultValue: 17.5 },
  { key: 'kp_alt_pitch', label: 'Alt -> Pitch Kp', unit: 'rad/m', min: 0.01, max: 0.25, step: 0.01, defaultValue: 0.09, description: 'Uncoupled altitude-to-pitch gain (try high values on climbs!)' },
  { key: 'kp_spd_thr', label: 'Speed -> Throttle Kp', unit: 'N/(m/s)', min: 0.05, max: 1.5, step: 0.05, defaultValue: 0.35 },
  { key: 'l1_distance', label: 'Turn Lookahead', unit: 'm', min: 10, max: 70, step: 1, defaultValue: 26 },
  { key: 'max_bank_deg', label: 'Max Bank Angle', unit: 'deg', min: 20, max: 65, step: 1, defaultValue: 48 },
];

/**
 * Uncoupled Altitude->Pitch & Airspeed->Throttle PID for educational contrast against TECS.
 * Lets users see why naive pitch-for-altitude risks pitching into a stall when airspeed is low.
 */
export class FixedWingNaivePidController implements FlightController {
  readonly id = 'wing_naive_pid' as const;
  readonly name = 'Uncoupled Alt/Speed PID (Compare vs TECS)';
  readonly shortName = 'Naive Alt/Spd PID';
  readonly kind = 'fixed_wing' as const;
  readonly isManual = false;
  readonly summary = 'Uncoupled altitude->pitch and airspeed->throttle loops — compare against TECS during steep climbs!';
  readonly gains = NAIVE_PID_GAINS;

  reset(): void {
    // Stateless
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as FixedWingSpec;
    const { state, ref, gains } = ctx;

    const totalMaxT = spec.propulsion.motors.length * spec.propulsion.maxThrustPerMotorN;
    const targetSpd = gains.cruise_airspeed ?? spec.envelope.cruiseAirspeedMps;
    const kpAltPitch = gains.kp_alt_pitch ?? 0.09;
    const kpSpdThr = (gains.kp_spd_thr ?? 0.35) * (totalMaxT / 2.0);
    const l1Dist = gains.l1_distance ?? 26;
    const maxBankRad = (gains.max_bank_deg ?? 48) * DEG2RAD;

    const target: Vec3 = ctx.evalRefAt ? ctx.evalRefAt(state.t + 1.2).position : ref.position;
    const bankCmd = l1BankCommand(
      [state.position[0], state.position[1]],
      [state.velocity[0], state.velocity[1]],
      [target[0], target[1]],
      Math.max(state.airspeed, 5.0),
      l1Dist,
      maxBankRad,
    );

    // Uncoupled: pitch ONLY looks at altitude (+ level trim), throttle ONLY looks at airspeed
    const vRef = Math.max(spec.envelope.minAirspeedMps, state.airspeed);
    const qBarS = 0.5 * 1.225 * vRef * vRef * spec.wingAreaM2;
    const alphaLevel = clamp(
      ((spec.massKg * G) / Math.max(0.2, qBarS) - spec.aero.cl0) / Math.max(0.5, spec.aero.clAlpha),
      0.0,
      spec.aero.alphaStallRad * 0.75,
    );
    const pitchCmd = clamp(
      alphaLevel + kpAltPitch * (target[2] - state.position[2]),
      -26 * DEG2RAD,
      32 * DEG2RAD,
    );
    const throttleN = clamp(
      spec.envelope.trimThrottleN + kpSpdThr * (targetSpd - state.airspeed),
      0,
      totalMaxT,
    );

    const { pitch, bank } = bodyAxisPitchBank(state.quat);
    const rollElev = 0.75 * (bankCmd - bank) - 0.10 * state.omega[0];
    const pitchElev = 1.05 * (pitchCmd - pitch) - 0.12 * state.omega[1];

    return {
      wrench: { forceBody: [throttleN, 0, 0], momentBody: [rollElev, pitchElev, -0.01 * state.omega[2]] },
      solveMs: performance.now() - t0,
      debug: {
        vectorOriginEnu: state.position,
        vectorTargetEnu: target,
        vectorLabel: 'Target',
      },
    };
  }
}
