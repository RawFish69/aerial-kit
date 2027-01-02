import type { FixedWingSpec } from '../airframes/specs';
import {
  clamp,
  levelFrdQuat,
  mat3MulVec,
  mat3TMulVec,
  qIntegrate,
  qMul,
  qNormalize,
  quatToRotMat,
  v3Add,
  v3AddScaled,
  v3Copy,
  v3Cross,
  v3Norm,
  v3Sub,
  type Quat,
  type Vec3,
} from '../math/vec3';
import {
  DEFAULT_REALISM,
  type PhysicsVectors,
  type RealismConfig,
  type SimState,
  type TerrainHeightFn,
  type Wrench,
} from './types';
import { WindModel } from './wind';

const G = 9.81;
const RHO = 1.225;
const MAX_OMEGA = 15.0;

/**
 * Beard & McLain linear lift blended into a flat-plate stall model.
 * Matches `aerial_kit/dynamics/fixed_wing.py:lift_coefficient`.
 */
export function liftCoefficient(
  alphaRad: number,
  cl0: number,
  clAlpha: number,
  alphaStallRad: number,
  stallBlendRate: number,
): number {
  const linear = cl0 + clAlpha * alphaRad;
  const flatPlate = 2 * Math.sign(alphaRad || 1) * Math.sin(alphaRad) ** 2 * Math.cos(alphaRad);
  const expPos = Math.exp(-stallBlendRate * (alphaRad - alphaStallRad));
  const expNeg = Math.exp(stallBlendRate * (alphaRad + alphaStallRad));
  const sigma = (1 + expPos + expNeg) / ((1 + expPos) * (1 + expNeg));
  return (1 - sigma) * linear + sigma * flatPlate;
}

/**
 * 6-DOF fixed-wing rigid-body + Beard & McLain aero plant (World ENU, Body FRD, RK4).
 * Supports both `AK W2 Mk1` (twin pusher with differential thrust) and
 * `AK W1 Mk1` (single pusher with switchable reaction torque, prop wash, and thrust offset).
 */
export class FixedWingPlant {
  readonly spec: FixedWingSpec;
  private state: SimState;
  private motorThrustN: number[];
  private elevonRad: [number, number] = [0, 0];
  private wind = new WindModel();
  private history: { t: number; state: SimState }[] = [];
  private vectors: PhysicsVectors = {};

  constructor(spec: FixedWingSpec) {
    this.spec = spec;
    this.motorThrustN = spec.propulsion.motors.map(() => spec.envelope.trimThrottleN / spec.propulsion.motors.length);
    this.state = this.makeInitialState([0, 0, 28], 0);
  }

  private makeInitialState(pos: Vec3, headingRad: number): SimState {
    const v0 = this.spec.envelope.cruiseAirspeedMps;
    const nMotors = this.spec.propulsion.motors.length;
    const trimFrac = clamp(
      this.spec.envelope.trimThrottleN / (nMotors * this.spec.propulsion.maxThrustPerMotorN),
      0,
      1,
    );
    return {
      t: 0,
      position: v3Copy(pos),
      velocity: [v0 * Math.cos(headingRad), v0 * Math.sin(headingRad), 0],
      quat: levelFrdQuat(headingRad),
      omega: [0, 0, 0],
      motorOutputs: Array.from({ length: nMotors }, () => trimFrac),
      elevonsRad: [0, 0],
      batterySoc: 1.0,
      batteryVoltage: nMotors === 2 ? 8.4 : 16.8,
      airspeed: v0,
      alphaRad: 0.04,
      betaRad: 0,
      stalled: false,
      crashed: false,
      windEnu: [0, 0, 0],
    };
  }

  reset(pos: Vec3 = [0, 0, 28], headingRad = 0, vel?: Vec3, seed = 0x12345678): void {
    this.wind.reset(seed);
    this.state = this.makeInitialState(pos, headingRad);
    if (vel) {
      this.state.velocity = v3Copy(vel);
      this.state.airspeed = v3Norm(vel);
    }
    const nMotors = this.spec.propulsion.motors.length;
    const trimPerMotor = this.spec.envelope.trimThrottleN / nMotors;
    this.motorThrustN = Array.from({ length: nMotors }, () => trimPerMotor);
    this.elevonRad = [0, 0];
    this.history = [{ t: 0, state: this.cloneState(this.state) }];
    this.vectors = {};
  }

  getState(): SimState {
    return this.state;
  }

  getSensedState(imuDelayMs: number): SimState {
    if (imuDelayMs <= 0.5 || this.history.length <= 1) return this.state;
    const targetT = this.state.t - imuDelayMs * 0.001;
    for (let i = this.history.length - 1; i >= 0; i--) {
      if (this.history[i]!.t <= targetT) return this.history[i]!.state;
    }
    return this.history[0]!.state;
  }

  getPhysicsVectors(): PhysicsVectors {
    return this.vectors;
  }

  applyDisturbance(dvEnu: Vec3, dOmegaBody: Vec3): void {
    this.state.velocity = v3Add(this.state.velocity, dvEnu);
    this.state.omega = v3Add(this.state.omega, dOmegaBody);
  }

  applyFlipDisturbance(angleDeg = 75): void {
    const rad = (angleDeg * Math.PI) / 180;
    const qRoll: Quat = [Math.cos(rad / 2), Math.sin(rad / 2), 0, 0];
    this.state.quat = qNormalize(qMul(this.state.quat, qRoll));
    this.state.omega = [this.state.omega[0] + 3.0, this.state.omega[1] - 0.5, this.state.omega[2]];
  }

  /**
   * Priority-saturated allocator matching `aerial_kit/airframes/fixed_wing.py:allocate`:
   * - `wrench.forceBody[0]` = total thrust demand (N)
   * - `wrench.momentBody` = [roll_elevon_rad, pitch_elevon_rad, yaw_moment_nm]
   *   (pitch preserved first, roll second, differential thrust yaw third).
   */
  allocateWrench(wrench: Wrench): { motorThrustCmdN: number[]; elevonCmdRad: [number, number] } {
    const maxElev = this.spec.elevons.maxDeflectionRad;
    const deltaPitch = clamp(wrench.momentBody[1], -maxElev, maxElev);
    const rollHeadroom = maxElev - Math.abs(deltaPitch);
    const deltaRoll = clamp(wrench.momentBody[0], -rollHeadroom, rollHeadroom);
    // TE-up positive: right elevon up + left elevon down -> positive roll (right wing down)
    const elevL = clamp(deltaPitch - deltaRoll, -maxElev, maxElev);
    const elevR = clamp(deltaPitch + deltaRoll, -maxElev, maxElev);

    const nMotors = this.spec.propulsion.motors.length;
    const maxSingle = this.spec.propulsion.maxThrustPerMotorN;
    const totalMax = nMotors * maxSingle;
    const totalThrust = clamp(wrench.forceBody[0], 0, totalMax);

    if (nMotors === 2) {
      const mL = this.spec.propulsion.motors[0]!;
      const mR = this.spec.propulsion.motors[1]!;
      const sep = Math.max(0.01, Math.abs(mR.positionM[1] - mL.positionM[1]));
      const tc = totalThrust * 0.5;
      // Positive yaw in FRD is nose right -> left motor > right motor
      const qcDemand = wrench.momentBody[2] / sep;
      const yawHeadroom = Math.min(maxSingle - tc, tc);
      const qc = clamp(qcDemand, -yawHeadroom, yawHeadroom);
      return {
        motorThrustCmdN: [clamp(tc + qc, 0, maxSingle), clamp(tc - qc, 0, maxSingle)],
        elevonCmdRad: [elevL, elevR],
      };
    }

    return {
      motorThrustCmdN: [clamp(totalThrust, 0, maxSingle)],
      elevonCmdRad: [elevL, elevR],
    };
  }

  step(
    wrench: Wrench,
    dt: number,
    realism: RealismConfig = DEFAULT_REALISM,
    terrainHeight: TerrainHeightFn = () => 0,
  ): SimState {
    const { motorThrustCmdN, elevonCmdRad } = this.allocateWrench(wrench);

    const windEnu = this.wind.step(
      dt,
      realism.windSpeedMps,
      realism.windDirDeg,
      realism.gustIntensityMps,
    );
    this.state.windEnu = windEnu;

    // Motor thrust lag + optional fault
    const tauMotor = Math.max(0.004, this.spec.propulsion.thrustTauS * clamp(realism.motorLagScale, 0.2, 6.0));
    const aMotor = 1 - Math.exp(-dt / tauMotor);
    let totalThrust = 0;
    for (let i = 0; i < this.motorThrustN.length; i++) {
      const health = realism.failedMotorIndex === i ? 0.25 : 1.0;
      const target = (motorThrustCmdN[i] ?? 0) * health;
      this.motorThrustN[i] = this.motorThrustN[i]! + aMotor * (target - this.motorThrustN[i]!);
      totalThrust += this.motorThrustN[i]!;
    }

    // Servo lag on elevons
    const aServo = 1 - Math.exp(-dt / Math.max(0.005, this.spec.elevons.servoTauS));
    this.elevonRad[0] = this.elevonRad[0] + aServo * (elevonCmdRad[0] - this.elevonRad[0]);
    this.elevonRad[1] = this.elevonRad[1] + aServo * (elevonCmdRad[1] - this.elevonRad[1]);

    // Battery estimate (2S for twin, 4S for single)
    const cells = this.spec.propulsion.motors.length === 2 ? 2 : 4;
    const capAs = (cells === 2 ? 450 : 1300) * 3.6;
    const curA = 1.0 + totalThrust * (cells === 2 ? 3.5 : 2.8);
    this.state.batterySoc = clamp(this.state.batterySoc - (curA * dt) / capAs, 0.05, 1.0);
    const ocv = cells * (3.5 + 0.7 * this.state.batterySoc);
    this.state.batteryVoltage = Math.max(cells * 3.1, ocv - curA * 0.03);

    const deltaE = 0.5 * (this.elevonRad[0] + this.elevonRad[1]);
    const deltaA = 0.5 * (this.elevonRad[1] - this.elevonRad[0]);

    // Propulsion body force & moments (FRD)
    const propForceBody: Vec3 = [totalThrust, 0, 0];
    let propMx = 0;
    let propMy = 0;
    let propMz = 0;
    for (let i = 0; i < this.spec.propulsion.motors.length; i++) {
      const m = this.spec.propulsion.motors[i]!;
      const ti = this.motorThrustN[i]!;
      // r x [ti, 0, 0] = [0, z*ti, -y*ti]
      if (this.spec.propulsion.enableThrustOffset) {
        propMy += m.positionM[2] * ti;
      }
      // Differential thrust yaw in FRD: left motor (y < 0) -> -y*ti > 0 (nose right)
      propMz += -m.positionM[1] * ti;
      if (this.spec.propulsion.enableReactionTorque && realism.enableTorqueRoll) {
        propMx += -m.spin * this.spec.propulsion.reactionTorquePerN * ti;
      }
    }

    const totalMaxT = this.spec.propulsion.motors.length * this.spec.propulsion.maxThrustPerMotorN;
    const propWashScale =
      this.spec.propulsion.enablePropWash && realism.enablePropWash
        ? 1 + this.spec.propulsion.propWashGain * (totalThrust / Math.max(1e-4, totalMaxT)) * 6.0
        : 1.0;

    const aero = this.spec.aero;
    const S = this.spec.wingAreaM2;
    const b = this.spec.wingspanM;
    const c = this.spec.meanChordM;
    const [Ix, Iy, Iz] = this.spec.inertiaKgM2;

    const computeAero = (vel: Vec3, q: Quat, om: Vec3) => {
      const R = quatToRotMat(q);
      const vAirWorld = v3Sub(vel, windEnu);
      const vAirBody = mat3TMulVec(R, vAirWorld);
      const [ua, va, wa] = vAirBody;
      const V = Math.hypot(ua, va, wa);
      const Vsafe = Math.max(V, 0.5);
      const alpha = Math.atan2(wa, Math.abs(ua) < 1e-4 ? (ua >= 0 ? 1e-4 : -1e-4) : ua);
      const beta = Math.asin(clamp(va / Vsafe, -1, 1));
      const qBar = 0.5 * RHO * V * V;

      const cl = liftCoefficient(alpha, aero.cl0, aero.clAlpha, aero.alphaStallRad, aero.stallBlendRate);
      // Post-stall drag rise blended smoothly with alpha
      const stallFrac = 1 / (1 + Math.exp(-aero.stallBlendRate * (Math.abs(alpha) - aero.alphaStallRad)));
      const cdLinear = aero.cd0 + aero.kInduced * cl * cl;
      const cdFlat = aero.cd0 + 1.8 * Math.sin(alpha) ** 2;
      const cd = (1 - stallFrac) * cdLinear + stallFrac * cdFlat;
      // Lateral side-force from winglets/fuselage
      const cy = -0.35 * beta;

      const lift = qBar * S * cl;
      const drag = qBar * S * cd;
      const side = qBar * S * cy;

      const ca = Math.cos(alpha);
      const sa = Math.sin(alpha);
      // Wind-to-body FRD force transform
      const fxAero = -drag * ca + lift * sa;
      const fyAero = side;
      const fzAero = -drag * sa - lift * ca;

      const [p, qRate, r] = om;
      const pHat = (b / (2 * Vsafe)) * p;
      const qHat = (c / (2 * Vsafe)) * qRate;
      const rHat = (b / (2 * Vsafe)) * r;

      // Minimum control authority dynamic pressure from propwash even at very low airspeed
      const qBarCtrl = Math.max(qBar * propWashScale, this.spec.propulsion.enablePropWash && realism.enablePropWash ? 0.5 * RHO * (totalThrust * 2.5) : 0);

      const L = qBar * S * b * (aero.clBeta * beta + aero.clP * pHat) + qBarCtrl * S * b * (aero.clDeltaA * deltaA);
      const M = qBar * S * c * (aero.cm0 + aero.cmAlpha * alpha + aero.cmQ * qHat) + qBarCtrl * S * c * (aero.cmDeltaE * deltaE);
      const N = qBar * S * b * (aero.cnBeta * beta + aero.cnR * rHat);

      return {
        R,
        vAirWorld,
        V,
        alpha,
        beta,
        lift,
        drag,
        fxAero,
        fyAero,
        fzAero,
        L,
        M,
        N,
      };
    };

    const deriv = (pos: Vec3, vel: Vec3, q: Quat, om: Vec3) => {
      const a = computeAero(vel, q, om);
      const fBody: Vec3 = [
        a.fxAero + propForceBody[0],
        a.fyAero + propForceBody[1],
        a.fzAero + propForceBody[2],
      ];
      const fWorld = mat3MulVec(a.R, fBody);
      const acc: Vec3 = [
        fWorld[0] / this.spec.massKg,
        fWorld[1] / this.spec.massKg,
        fWorld[2] / this.spec.massKg - G,
      ];
      const Iom: Vec3 = [Ix * om[0], Iy * om[1], Iz * om[2]];
      const gyro = v3Cross(om, Iom);
      const alphaOm: Vec3 = [
        (a.L + propMx - gyro[0]) / Ix,
        (a.M + propMy - gyro[1]) / Iy,
        (a.N + propMz - gyro[2]) / Iz,
      ];
      return { vel, acc, om, alphaOm };
    };

    const s0 = this.state;
    const k1 = deriv(s0.position, s0.velocity, s0.quat, s0.omega);
    const k2 = deriv(
      v3AddScaled(s0.position, k1.vel, 0.5 * dt),
      v3AddScaled(s0.velocity, k1.acc, 0.5 * dt),
      qIntegrate(s0.quat, k1.om, 0.5 * dt),
      v3AddScaled(s0.omega, k1.alphaOm, 0.5 * dt),
    );
    const k3 = deriv(
      v3AddScaled(s0.position, k2.vel, 0.5 * dt),
      v3AddScaled(s0.velocity, k2.acc, 0.5 * dt),
      qIntegrate(s0.quat, k2.om, 0.5 * dt),
      v3AddScaled(s0.omega, k2.alphaOm, 0.5 * dt),
    );
    const k4 = deriv(
      v3AddScaled(s0.position, k3.vel, dt),
      v3AddScaled(s0.velocity, k3.acc, dt),
      qIntegrate(s0.quat, k3.om, dt),
      v3AddScaled(s0.omega, k3.alphaOm, dt),
    );

    const nextPos: Vec3 = [
      s0.position[0] + (dt / 6) * (k1.vel[0] + 2 * k2.vel[0] + 2 * k3.vel[0] + k4.vel[0]),
      s0.position[1] + (dt / 6) * (k1.vel[1] + 2 * k2.vel[1] + 2 * k3.vel[1] + k4.vel[1]),
      s0.position[2] + (dt / 6) * (k1.vel[2] + 2 * k2.vel[2] + 2 * k3.vel[2] + k4.vel[2]),
    ];
    const nextVel: Vec3 = [
      s0.velocity[0] + (dt / 6) * (k1.acc[0] + 2 * k2.acc[0] + 2 * k3.acc[0] + k4.acc[0]),
      s0.velocity[1] + (dt / 6) * (k1.acc[1] + 2 * k2.acc[1] + 2 * k3.acc[1] + k4.acc[1]),
      s0.velocity[2] + (dt / 6) * (k1.acc[2] + 2 * k2.acc[2] + 2 * k3.acc[2] + k4.acc[2]),
    ];
    const nextOm: Vec3 = [
      clamp(s0.omega[0] + (dt / 6) * (k1.alphaOm[0] + 2 * k2.alphaOm[0] + 2 * k3.alphaOm[0] + k4.alphaOm[0]), -MAX_OMEGA, MAX_OMEGA),
      clamp(s0.omega[1] + (dt / 6) * (k1.alphaOm[1] + 2 * k2.alphaOm[1] + 2 * k3.alphaOm[1] + k4.alphaOm[1]), -MAX_OMEGA, MAX_OMEGA),
      clamp(s0.omega[2] + (dt / 6) * (k1.alphaOm[2] + 2 * k2.alphaOm[2] + 2 * k3.alphaOm[2] + k4.alphaOm[2]), -MAX_OMEGA, MAX_OMEGA),
    ];
    const avgOm: Vec3 = [
      (k1.om[0] + 2 * k2.om[0] + 2 * k3.om[0] + k4.om[0]) / 6,
      (k1.om[1] + 2 * k2.om[1] + 2 * k3.om[1] + k4.om[1]) / 6,
      (k1.om[2] + 2 * k2.om[2] + 2 * k3.om[2] + k4.om[2]) / 6,
    ];
    const nextQuat = qIntegrate(s0.quat, avgOm, dt);

    // Terrain contact
    const minZ = terrainHeight(nextPos[0], nextPos[1]) + 0.08;
    let crashed = false;
    if (nextPos[2] <= minZ) {
      nextPos[2] = minZ;
      const spd = v3Norm(nextVel);
      if (spd > 4.5 || -nextVel[2] > 2.5) {
        crashed = true;
      }
      nextVel[2] = Math.max(0, -nextVel[2] * 0.1);
      nextVel[0] *= 0.7;
      nextVel[1] *= 0.7;
      nextOm[0] *= 0.5;
      nextOm[1] *= 0.5;
      nextOm[2] *= 0.5;
    }

    const finalAero = computeAero(nextVel, nextQuat, nextOm);
    const stalled =
      Math.abs(finalAero.alpha) > aero.alphaStallRad ||
      (finalAero.V < this.spec.envelope.minAirspeedMps * 0.92 && nextPos[2] > minZ + 0.5);

    this.state = {
      ...s0,
      t: s0.t + dt,
      position: nextPos,
      velocity: nextVel,
      quat: nextQuat,
      omega: nextOm,
      motorOutputs: this.motorThrustN.map((t) => clamp(t / this.spec.propulsion.maxThrustPerMotorN, 0, 1)),
      elevonsRad: [this.elevonRad[0], this.elevonRad[1]],
      airspeed: finalAero.V,
      alphaRad: finalAero.alpha,
      betaRad: finalAero.beta,
      stalled,
      crashed: s0.crashed || crashed,
      windEnu,
    };

    // Update X-Ray aero vectors in world ENU
    const ca = Math.cos(finalAero.alpha);
    const sa = Math.sin(finalAero.alpha);
    const liftBody: Vec3 = [finalAero.lift * sa, 0, -finalAero.lift * ca];
    const dragBody: Vec3 = [-finalAero.drag * ca, 0, -finalAero.drag * sa];
    this.vectors = {
      liftEnu: mat3MulVec(finalAero.R, liftBody),
      dragEnu: mat3MulVec(finalAero.R, dragBody),
      thrustEnu: mat3MulVec(finalAero.R, propForceBody),
      relWindEnu: [-finalAero.vAirWorld[0], -finalAero.vAirWorld[1], -finalAero.vAirWorld[2]],
    };

    this.history.push({ t: this.state.t, state: this.cloneState(this.state) });
    if (this.history.length > 48) {
      this.history.shift();
    }

    return this.state;
  }

  private cloneState(s: SimState): SimState {
    return {
      ...s,
      position: v3Copy(s.position),
      velocity: v3Copy(s.velocity),
      quat: [s.quat[0], s.quat[1], s.quat[2], s.quat[3]],
      omega: v3Copy(s.omega),
      motorOutputs: [...s.motorOutputs],
      elevonsRad: [s.elevonsRad[0], s.elevonsRad[1]],
      windEnu: v3Copy(s.windEnu),
    };
  }
}
