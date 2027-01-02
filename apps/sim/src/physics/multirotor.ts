import type { MultirotorSpec } from '../airframes/specs';
import { solveLinearSystem } from '../math/matrix';
import {
  clamp,
  levelFluQuat,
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
const MAX_OMEGA = 30.0;

/**
 * 6-DOF actuator-level multirotor plant (World ENU, Body FLU, RK4).
 *
 * Includes:
 * - Exact 4-rotor allocation matrix inverse from rotor geometry & yaw coeff
 * - First-order motor thrust lag (scaled by realism.motorLagScale)
 * - Optional single-motor power loss (realism.failedMotorIndex)
 * - Cheeseman-Bennett ground effect near terrain
 * - Air-relative linear + quadratic drag with Gauss-Markov wind gusts
 * - Full Euler rotational dynamics: I * omega_dot + omega x (I * omega) = M
 * - Optional IMU feedback delay ring buffer (realism.imuDelayMs)
 */
export class MultirotorPlant {
  readonly spec: MultirotorSpec;
  private readonly allocInv: Float64Array; // 4x4 row-major mapping [Fz, Mx, My, Mz] -> [T0..T3]
  private state: SimState;
  private motorThrustN: [number, number, number, number] = [0, 0, 0, 0];
  private lastCmdNorm: [number, number, number, number] = [0, 0, 0, 0];
  private wind = new WindModel();
  private history: { t: number; state: SimState }[] = [];
  private vectors: PhysicsVectors = {};

  constructor(spec: MultirotorSpec) {
    this.spec = spec;
    this.allocInv = this.buildAllocationInverse(spec);
    this.state = this.makeInitialState([0, 0, 2.0], 0);
  }

  private buildAllocationInverse(spec: MultirotorSpec): Float64Array {
    // Forward matrix B: [Fz, Mx, My, Mz]^T = B * [T0, T1, T2, T3]^T
    // In FLU: r x [0,0,T] = [y*T, -x*T, 0]; reaction torque = -spin * k_yaw * T
    const B = new Float64Array(16);
    for (let i = 0; i < 4; i++) {
      const r = spec.rotors[i]!;
      B[0 * 4 + i] = 1.0;
      B[1 * 4 + i] = r.positionM[1];
      B[2 * 4 + i] = -r.positionM[0];
      B[3 * 4 + i] = -r.spin * spec.yawTorqueCoeffM;
    }
    const inv = new Float64Array(16);
    for (let col = 0; col < 4; col++) {
      const e = new Float64Array(4);
      e[col] = 1.0;
      const x = solveLinearSystem(B, e, 4);
      for (let row = 0; row < 4; row++) {
        inv[row * 4 + col] = x[row]!;
      }
    }
    return inv;
  }

  private hoverCommands(): [number, number, number, number] {
    return this.allocateWrench({
      forceBody: [0, 0, this.spec.massKg * G],
      momentBody: [0, 0, 0],
    });
  }

  private makeInitialState(pos: Vec3, headingRad: number): SimState {
    const hoverFrac = this.hoverCommands();
    return {
      t: 0,
      position: v3Copy(pos),
      velocity: [0, 0, 0],
      quat: levelFluQuat(headingRad),
      omega: [0, 0, 0],
      motorOutputs: [...hoverFrac],
      elevonsRad: [0, 0],
      batterySoc: 1.0,
      batteryVoltage: this.spec.batteryCells * this.spec.cellFullV,
      airspeed: 0,
      alphaRad: 0,
      betaRad: 0,
      stalled: false,
      crashed: false,
      windEnu: [0, 0, 0],
    };
  }

  reset(pos: Vec3 = [0, 0, 2.0], headingRad = 0, vel: Vec3 = [0, 0, 0], seed = 0x12345678): void {
    this.wind.reset(seed);
    this.state = this.makeInitialState(pos, headingRad);
    this.state.velocity = v3Copy(vel);
    const hoverFrac = this.hoverCommands();
    const maxT = this.spec.maxThrustPerMotorN;
    this.motorThrustN = [
      hoverFrac[0] * maxT,
      hoverFrac[1] * maxT,
      hoverFrac[2] * maxT,
      hoverFrac[3] * maxT,
    ];
    this.lastCmdNorm = hoverFrac;
    this.history = [{ t: 0, state: this.cloneState(this.state) }];
    this.vectors = {};
  }

  getState(): SimState {
    return this.state;
  }

  /** Returns delayed state when `imuDelayMs > 0` to test feedback latency sensitivity. */
  getSensedState(imuDelayMs: number): SimState {
    if (imuDelayMs <= 0.5 || this.history.length <= 1) return this.state;
    const targetT = this.state.t - imuDelayMs * 0.001;
    for (let i = this.history.length - 1; i >= 0; i--) {
      if (this.history[i]!.t <= targetT) {
        return this.history[i]!.state;
      }
    }
    return this.history[0]!.state;
  }

  getPhysicsVectors(): PhysicsVectors {
    return this.vectors;
  }

  /** Apply an instantaneous world velocity kick and body-rate impulse (disturbance testing). */
  applyDisturbance(dvEnu: Vec3, dOmegaBody: Vec3): void {
    this.state.velocity = v3Add(this.state.velocity, dvEnu);
    this.state.omega = v3Add(this.state.omega, dOmegaBody);
  }

  /** Instantly roll the quad by `angleDeg` around body +X (e.g. 130° recovery test). */
  applyFlipDisturbance(angleDeg = 130): void {
    const rad = (angleDeg * Math.PI) / 180;
    const qFlip: Quat = [Math.cos(rad / 2), Math.sin(rad / 2), 0, 0];
    this.state.quat = qNormalize(qMul(this.state.quat, qFlip));
    this.state.omega = [this.state.omega[0] + 4.5, this.state.omega[1] + 1.0, this.state.omega[2]];
  }

  /** Convert a body FLU Wrench into normalized [0..1] per-motor commands. */
  allocateWrench(wrench: Wrench): [number, number, number, number] {
    const w = [
      wrench.forceBody[2],
      wrench.momentBody[0],
      wrench.momentBody[1],
      wrench.momentBody[2],
    ];
    const maxT = this.spec.maxThrustPerMotorN;
    const out: [number, number, number, number] = [0, 0, 0, 0];
    for (let i = 0; i < 4; i++) {
      const ti =
        this.allocInv[i * 4 + 0]! * w[0]! +
        this.allocInv[i * 4 + 1]! * w[1]! +
        this.allocInv[i * 4 + 2]! * w[2]! +
        this.allocInv[i * 4 + 3]! * w[3]!;
      out[i] = clamp(ti / maxT, 0, 1);
    }
    return out;
  }

  step(
    wrench: Wrench,
    dt: number,
    realism: RealismConfig = DEFAULT_REALISM,
    terrainHeight: TerrainHeightFn = () => 0,
  ): SimState {
    const cmdNorm = this.allocateWrench(wrench);
    this.lastCmdNorm = cmdNorm;

    // Wind update
    const windEnu = this.wind.step(
      dt,
      realism.windSpeedMps,
      realism.windDirDeg,
      realism.gustIntensityMps,
    );
    this.state.windEnu = windEnu;

    // Battery open-circuit voltage & thrust scaling
    const ocv =
      this.spec.batteryCells *
      (this.spec.cellEmptyV + (this.spec.cellFullV - this.spec.cellEmptyV) * this.state.batterySoc);
    const fullV = this.spec.batteryCells * this.spec.cellFullV;
    const totalThrustPrev =
      this.motorThrustN[0] + this.motorThrustN[1] + this.motorThrustN[2] + this.motorThrustN[3];
    // Simple momentum-theory power draw estimate
    const estCurrentA = clamp(2.0 + totalThrustPrev * 1.45, 1.5, 95);
    const packV = Math.max(this.spec.batteryCells * 3.1, ocv - estCurrentA * this.spec.batteryInternalResOhm);
    const voltScale = clamp(packV / fullV, 0.72, 1.0);
    // Gentle battery drain
    const capAs = this.spec.batteryCapacityMah * 3.6;
    this.state.batterySoc = clamp(this.state.batterySoc - (estCurrentA * dt) / capAs, 0.05, 1.0);
    this.state.batteryVoltage = packV;

    // First-order motor thrust lag + optional single-motor fault
    const tau = Math.max(0.002, this.spec.motorTauS * clamp(realism.motorLagScale, 0.2, 6.0));
    const alphaLag = 1 - Math.exp(-dt / tau);
    for (let i = 0; i < 4; i++) {
      const health = realism.failedMotorIndex === i ? 0.35 : 1.0;
      const targetT = cmdNorm[i]! * this.spec.maxThrustPerMotorN * voltScale * health;
      this.motorThrustN[i] = this.motorThrustN[i]! + alphaLag * (targetT - this.motorThrustN[i]!);
    }

    // Ground effect factor (Cheeseman-Bennett)
    const groundZ = terrainHeight(this.state.position[0], this.state.position[1]);
    const agl = Math.max(0.04, this.state.position[2] - groundZ);
    const rotorR = 0.5 * this.spec.propDiameterM;
    let geFactor = 1.0;
    if (this.spec.groundEffect && agl < 0.8) {
      const ratio = rotorR / (4 * agl);
      geFactor = clamp(1 / Math.max(0.72, 1 - ratio * ratio), 1.0, 1.35);
    }

    // Net motor force & moments in body FLU
    let fzBody = 0;
    let mxBody = 0;
    let myBody = 0;
    let mzBody = 0;
    const effThrusts: [number, number, number, number] = [0, 0, 0, 0];
    for (let i = 0; i < 4; i++) {
      const r = this.spec.rotors[i]!;
      const tEff = this.motorThrustN[i]! * geFactor;
      effThrusts[i] = tEff;
      fzBody += tEff;
      mxBody += r.positionM[1] * tEff;
      myBody += -r.positionM[0] * tEff;
      mzBody += -r.spin * this.spec.yawTorqueCoeffM * tEff;
    }

    // RK4 rigid-body step
    const s0 = this.state;
    const deriv = (pos: Vec3, vel: Vec3, q: Quat, om: Vec3) => {
      const R = quatToRotMat(q);
      const vRelWorld = v3Sub(vel, windEnu);
      const vRelBody = mat3TMulVec(R, vRelWorld);
      const speedRel = v3Norm(vRelBody);
      // Linear + mild quadratic parasitic drag in body frame
      const dragBody: Vec3 = [
        -(this.spec.linearDrag[0] + 0.014 * speedRel) * vRelBody[0],
        -(this.spec.linearDrag[1] + 0.014 * speedRel) * vRelBody[1],
        -(this.spec.linearDrag[2] + 0.022 * speedRel) * vRelBody[2],
      ];
      const forceBody: Vec3 = [dragBody[0], dragBody[1], fzBody + dragBody[2]];
      const forceWorld = mat3MulVec(R, forceBody);
      const acc: Vec3 = [
        forceWorld[0] / this.spec.massKg,
        forceWorld[1] / this.spec.massKg,
        forceWorld[2] / this.spec.massKg - G,
      ];

      // Euler rotational equations: I * omega_dot = M - omega x (I * omega)
      const [Ix, Iy, Iz] = this.spec.inertiaKgM2;
      const Iom: Vec3 = [Ix * om[0], Iy * om[1], Iz * om[2]];
      const gyro = v3Cross(om, Iom);
      // Slight aerodynamic rotational damping
      const alpha: Vec3 = [
        (mxBody - gyro[0] - 0.0012 * om[0]) / Ix,
        (myBody - gyro[1] - 0.0012 * om[1]) / Iy,
        (mzBody - gyro[2] - 0.0018 * om[2]) / Iz,
      ];
      return { vel, acc, om, alpha };
    };

    const k1 = deriv(s0.position, s0.velocity, s0.quat, s0.omega);
    const k2 = deriv(
      v3AddScaled(s0.position, k1.vel, 0.5 * dt),
      v3AddScaled(s0.velocity, k1.acc, 0.5 * dt),
      qIntegrate(s0.quat, k1.om, 0.5 * dt),
      v3AddScaled(s0.omega, k1.alpha, 0.5 * dt),
    );
    const k3 = deriv(
      v3AddScaled(s0.position, k2.vel, 0.5 * dt),
      v3AddScaled(s0.velocity, k2.acc, 0.5 * dt),
      qIntegrate(s0.quat, k2.om, 0.5 * dt),
      v3AddScaled(s0.omega, k2.alpha, 0.5 * dt),
    );
    const k4 = deriv(
      v3AddScaled(s0.position, k3.vel, dt),
      v3AddScaled(s0.velocity, k3.acc, dt),
      qIntegrate(s0.quat, k3.om, dt),
      v3AddScaled(s0.omega, k3.alpha, dt),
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
      clamp(s0.omega[0] + (dt / 6) * (k1.alpha[0] + 2 * k2.alpha[0] + 2 * k3.alpha[0] + k4.alpha[0]), -MAX_OMEGA, MAX_OMEGA),
      clamp(s0.omega[1] + (dt / 6) * (k1.alpha[1] + 2 * k2.alpha[1] + 2 * k3.alpha[1] + k4.alpha[1]), -MAX_OMEGA, MAX_OMEGA),
      clamp(s0.omega[2] + (dt / 6) * (k1.alpha[2] + 2 * k2.alpha[2] + 2 * k3.alpha[2] + k4.alpha[2]), -MAX_OMEGA, MAX_OMEGA),
    ];
    const avgOm: Vec3 = [
      (k1.om[0] + 2 * k2.om[0] + 2 * k3.om[0] + k4.om[0]) / 6,
      (k1.om[1] + 2 * k2.om[1] + 2 * k3.om[1] + k4.om[1]) / 6,
      (k1.om[2] + 2 * k2.om[2] + 2 * k3.om[2] + k4.om[2]) / 6,
    ];
    let nextQuat = qIntegrate(s0.quat, avgOm, dt);

    // Terrain ground contact (clean landing skid bounce + friction)
    const minZ = terrainHeight(nextPos[0], nextPos[1]) + 0.04;
    let crashed = false;
    if (nextPos[2] <= minZ) {
      const impactSpeed = -nextVel[2];
      nextPos[2] = minZ;
      if (impactSpeed > 6.5) {
        crashed = true;
      }
      nextVel[2] = Math.max(0, -nextVel[2] * 0.15);
      nextVel[0] *= 0.82;
      nextVel[1] *= 0.82;
      nextOm[0] *= 0.6;
      nextOm[1] *= 0.6;
      nextOm[2] *= 0.7;
      // Gently level out on ground skids if nearly upright
      const R = quatToRotMat(nextQuat);
      if (R[8] < 0.25 && impactSpeed > 2.0) {
        crashed = true;
      }
    }

    const vAir = v3Sub(nextVel, windEnu);
    this.state = {
      ...s0,
      t: s0.t + dt,
      position: nextPos,
      velocity: nextVel,
      quat: nextQuat,
      omega: nextOm,
      motorOutputs: [
        this.motorThrustN[0] / this.spec.maxThrustPerMotorN,
        this.motorThrustN[1] / this.spec.maxThrustPerMotorN,
        this.motorThrustN[2] / this.spec.maxThrustPerMotorN,
        this.motorThrustN[3] / this.spec.maxThrustPerMotorN,
      ],
      airspeed: v3Norm(vAir),
      crashed: s0.crashed || crashed,
      windEnu,
    };

    // Update X-Ray rotor thrust vectors in ENU
    const R = quatToRotMat(nextQuat);
    const thrustAxisWorld = mat3MulVec(R, [0, 0, 1]);
    this.vectors = {
      rotorThrusts: this.spec.rotors.map((r, i) => {
        const offsetEnu = mat3MulVec(R, r.positionM);
        const t = effThrusts[i]!;
        return {
          originEnu: v3Add(nextPos, offsetEnu),
          vectorEnu: [
            thrustAxisWorld[0] * t,
            thrustAxisWorld[1] * t,
            thrustAxisWorld[2] * t,
          ],
          saturation: clamp(this.lastCmdNorm[i]!, 0, 1),
        };
      }),
    };

    // Push into ring buffer (keep last ~80 ms)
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
