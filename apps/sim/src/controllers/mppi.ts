import type { MultirotorSpec } from '../airframes/specs';
import {
  clamp,
  DEG2RAD,
  mat3TMulVec,
  quatToRotMat,
  v3Cross,
  yawOfQuat,
  type Vec3,
} from '../math/vec3';
import type { FlatReference, Obstacle } from '../planner/types';
import { attitudeError, limitTilt, rotationFromThrustAndYaw } from './cascade';
import type { ControllerContext, ControllerOutput, FlightController, GainDef } from './types';

const G = 9.81;

const MPPI_GAINS: readonly GainDef[] = [
  { key: 'samples', label: 'Rollout Samples K', min: 32, max: 256, step: 16, defaultValue: 128, description: 'Parallel noisy trajectory rollouts per update' },
  { key: 'horizon', label: 'Horizon Steps N', min: 8, max: 20, step: 1, defaultValue: 14, description: 'Lookahead steps (dt = 0.08s)' },
  { key: 'sigma', label: 'Exploration Noise σ', unit: 'm/s²', min: 1.0, max: 10.0, step: 0.5, defaultValue: 4.5, description: 'Acceleration perturbation std-dev' },
  { key: 'temperature', label: 'Relative Temp λ', min: 0.05, max: 1.5, step: 0.05, defaultValue: 0.25, description: 'Softmax weight sharpness (relative to median-min cost)' },
  { key: 'obs_weight', label: 'Obstacle Weight', min: 0, max: 300, step: 10, defaultValue: 140, description: 'SDF obstacle repulsion cost weight' },
  { key: 'obs_margin', label: 'Safety Margin', unit: 'm', min: 0.3, max: 2.5, step: 0.1, defaultValue: 1.0, description: 'Extra clearance around pylons & posts' },
  { key: 'max_accel', label: 'Max Accel', unit: 'm/s²', min: 4, max: 24, step: 0.5, defaultValue: 14, description: 'Box bound on sampled accelerations' },
];

/** Signed distance to a vertical cylinder obstacle (negative inside). */
function cylinderSdf(x: number, y: number, z: number, obs: Obstacle): number {
  const dh = Math.hypot(x - obs.centerXy[0], y - obs.centerXy[1]) - obs.radius;
  const dv = Math.max(obs.zMin - z, z - obs.zMax);
  const out = Math.hypot(Math.max(dh, 0), Math.max(dv, 0));
  return out + Math.min(Math.max(dh, dv), 0);
}

/**
 * Warm-started Model Predictive Path Integral (MPPI) controller with SDF obstacle avoidance.
 * Port of `aerial_kit/controllers/mppi.py` (Williams et al. 2017) with relative temperature,
 * nominal + brake safety rollouts, and live 3D candidate trajectory fan visualization.
 */
export class MPPIController implements FlightController {
  readonly id = 'quad_mppi' as const;
  readonly name = 'MPPI (Sampling + Obstacle Avoidance)';
  readonly shortName = 'MPPI';
  readonly kind = 'multirotor' as const;
  readonly isManual = false;
  readonly summary = 'Sampling-based predictive control with SDF obstacle avoidance and live candidate trajectory fan.';
  readonly gains = MPPI_GAINS;

  private readonly planDt = 0.08;
  private readonly outerPeriod = 0.025; // 40 Hz outer sampling update
  private timeSinceSolve = 999;
  private uNom: Float64Array = new Float64Array(0); // length 3*N
  private nominalN = 0;
  private lastAccel: Vec3 = [0, 0, 0];
  private lastNominalPath: Vec3[] = [];
  private lastCandidateFan: Vec3[][] = [];
  private lastSolveMs = 0;
  private lastEss = 0;
  private rng = 0x9e3779b9;

  reset(): void {
    this.timeSinceSolve = 999;
    this.uNom = new Float64Array(0);
    this.nominalN = 0;
    this.lastAccel = [0, 0, 0];
    this.lastNominalPath = [];
    this.lastCandidateFan = [];
    this.lastSolveMs = 0;
    this.lastEss = 0;
    this.rng = 0x9e3779b9;
  }

  private randn(): number {
    let x = this.rng;
    x ^= x << 13;
    x ^= x >>> 17;
    x ^= x << 5;
    this.rng = x >>> 0;
    const u1 = Math.max(1e-7, (this.rng + 0.5) / 4294967296);

    x = this.rng;
    x ^= x << 13;
    x ^= x >>> 17;
    x ^= x << 5;
    this.rng = x >>> 0;
    const u2 = (this.rng + 0.5) / 4294967296;
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as MultirotorSpec;
    const { state, ref, evalRefAt, obstacles = [], gains, dt } = ctx;

    const K = clamp(Math.round(gains.samples ?? 128), 32, 256);
    const N = clamp(Math.round(gains.horizon ?? 14), 8, 20);
    const sigma = gains.sigma ?? 4.5;
    const relTemp = gains.temperature ?? 0.25;
    const obsWeight = gains.obs_weight ?? 140;
    const obsMargin = gains.obs_margin ?? 1.0;
    const maxAccel = gains.max_accel ?? 14;

    this.timeSinceSolve += dt;
    if (this.timeSinceSolve >= this.outerPeriod - 1e-6 || this.nominalN !== N) {
      this.timeSinceSolve = 0;

      if (this.nominalN !== N) {
        this.nominalN = N;
        this.uNom = new Float64Array(3 * N);
      } else {
        // Shift warm-started nominal plan forward by 1 step
        for (let k = 0; k < N - 1; k++) {
          this.uNom[k * 3 + 0] = this.uNom[(k + 1) * 3 + 0]!;
          this.uNom[k * 3 + 1] = this.uNom[(k + 1) * 3 + 1]!;
          this.uNom[k * 3 + 2] = this.uNom[(k + 1) * 3 + 2]!;
        }
        this.uNom[(N - 1) * 3 + 0] = 0;
        this.uNom[(N - 1) * 3 + 1] = 0;
        this.uNom[(N - 1) * 3 + 2] = 0;
      }

      const refs: FlatReference[] = [];
      for (let stepIdx = 1; stepIdx <= N; stepIdx++) {
        refs.push(evalRefAt ? evalRefAt(state.t + stepIdx * this.planDt) : ref);
      }

      // Total rollouts = K noisy + 2 safety rollouts (unperturbed nominal + zero-accel brake)
      const totalK = K + 2;
      const costs = new Float64Array(totalK);
      const uAll = new Float64Array(totalK * N * 3);
      const halfDt2 = 0.5 * this.planDt * this.planDt;

      // Keep top visual sample rollouts for the 3D ghost fan
      const fanIndices: number[] = [];
      const fanStride = Math.max(1, Math.floor(K / 18));
      const candidateFan: Vec3[][] = [];

      for (let s = 0; s < totalK; s++) {
        let px = state.position[0];
        let py = state.position[1];
        let pz = state.position[2];
        let vx = state.velocity[0];
        let vy = state.velocity[1];
        let vz = state.velocity[2];
        let cost = 0;

        const isNominal = s === K;
        const isBrake = s === K + 1;
        const saveFan = !isNominal && !isBrake && s % fanStride === 0 && candidateFan.length < 18;
        const pts: Vec3[] = saveFan ? [[px, py, pz]] : [];

        const baseOff = s * N * 3;
        for (let k = 0; k < N; k++) {
          let ax: number, ay: number, az: number;
          if (isBrake) {
            ax = clamp(-1.8 * vx, -maxAccel, maxAccel);
            ay = clamp(-1.8 * vy, -maxAccel, maxAccel);
            az = clamp(-1.8 * vz, -maxAccel, maxAccel);
          } else if (isNominal) {
            ax = clamp(this.uNom[k * 3 + 0]!, -maxAccel, maxAccel);
            ay = clamp(this.uNom[k * 3 + 1]!, -maxAccel, maxAccel);
            az = clamp(this.uNom[k * 3 + 2]!, -maxAccel, maxAccel);
          } else {
            ax = clamp(this.uNom[k * 3 + 0]! + sigma * this.randn(), -maxAccel, maxAccel);
            ay = clamp(this.uNom[k * 3 + 1]! + sigma * this.randn(), -maxAccel, maxAccel);
            az = clamp(this.uNom[k * 3 + 2]! + sigma * 0.6 * this.randn(), -maxAccel * 0.8, maxAccel * 0.8);
          }

          uAll[baseOff + k * 3 + 0] = ax;
          uAll[baseOff + k * 3 + 1] = ay;
          uAll[baseOff + k * 3 + 2] = az;

          // Double-integrator step
          px += vx * this.planDt + ax * halfDt2;
          py += vy * this.planDt + ay * halfDt2;
          pz += vz * this.planDt + az * halfDt2;
          vx += ax * this.planDt;
          vy += ay * this.planDt;
          vz += az * this.planDt;

          if (saveFan) pts.push([px, py, pz]);

          const rk = refs[k]!;
          const ex = px - rk.position[0];
          const ey = py - rk.position[1];
          const ez = pz - rk.position[2];
          const evx = vx - rk.velocity[0];
          const evy = vy - rk.velocity[1];
          const evz = vz - rk.velocity[2];
          const termScale = k === N - 1 ? 2.5 : 1.0;

          cost +=
            termScale * (8.0 * (ex * ex + ey * ey + ez * ez) + 0.9 * (evx * evx + evy * evy + evz * evz)) +
            0.06 * (ax * ax + ay * ay + az * az);

          // Floor clearance soft barrier
          if (pz < 0.7) {
            const pen = 0.7 - pz;
            cost += 120 * pen * pen;
          }

          // Cylinder obstacle SDF penalties
          if (obsWeight > 0 && obstacles.length > 0) {
            for (let oi = 0; oi < obstacles.length; oi++) {
              const d = cylinderSdf(px, py, pz, obstacles[oi]!);
              if (d < obsMargin) {
                const pen = obsMargin - d;
                cost += obsWeight * pen * pen;
              }
            }
          }
        }
        costs[s] = cost;
        if (saveFan) {
          fanIndices.push(s);
          candidateFan.push(pts);
        }
      }

      // Compute min & median cost for relative temperature scaling
      const sorted = Float64Array.from(costs).sort();
      const minCost = sorted[0]!;
      const medianCost = sorted[Math.floor(totalK / 2)]!;
      const lambda = Math.max(1e-3, relTemp * Math.max(0.5, medianCost - minCost));

      const weights = new Float64Array(totalK);
      let wSum = 0;
      for (let s = 0; s < totalK; s++) {
        const w = Math.exp(-(costs[s]! - minCost) / lambda);
        weights[s] = w;
        wSum += w;
      }

      let wSqSum = 0;
      for (let s = 0; s < totalK; s++) {
        const wn = weights[s]! / Math.max(1e-12, wSum);
        weights[s] = wn;
        wSqSum += wn * wn;
      }
      this.lastEss = 1 / Math.max(1e-9, wSqSum);

      // Update nominal control sequence
      this.uNom.fill(0);
      for (let s = 0; s < totalK; s++) {
        const ws = weights[s]!;
        if (ws < 1e-6) continue;
        const baseOff = s * N * 3;
        for (let idx = 0; idx < 3 * N; idx++) {
          this.uNom[idx] = this.uNom[idx]! + ws * uAll[baseOff + idx]!;
        }
      }

      // Roll out updated nominal path for visualization
      const nomPts: Vec3[] = [[state.position[0], state.position[1], state.position[2]]];
      let px = state.position[0], py = state.position[1], pz = state.position[2];
      let vx = state.velocity[0], vy = state.velocity[1], vz = state.velocity[2];
      for (let k = 0; k < N; k++) {
        const ax = this.uNom[k * 3 + 0]!;
        const ay = this.uNom[k * 3 + 1]!;
        const az = this.uNom[k * 3 + 2]!;
        px += vx * this.planDt + ax * halfDt2;
        py += vy * this.planDt + ay * halfDt2;
        pz += vz * this.planDt + az * halfDt2;
        vx += ax * this.planDt;
        vy += ay * this.planDt;
        vz += az * this.planDt;
        nomPts.push([px, py, pz]);
      }

      this.lastAccel = [this.uNom[0]!, this.uNom[1]!, this.uNom[2]!];
      this.lastNominalPath = nomPts;
      this.lastCandidateFan = candidateFan;
      this.lastSolveMs = performance.now() - t0;
    }

    // Inner attitude + rate loop to realize the MPPI acceleration command
    const rawThrust: Vec3 = [
      spec.massKg * this.lastAccel[0],
      spec.massKg * this.lastAccel[1],
      spec.massKg * (this.lastAccel[2] + G),
    ];
    const thrustW = limitTilt(rawThrust, 58 * DEG2RAD);
    const yawDes = ref.yaw !== null ? ref.yaw : yawOfQuat(state.quat);
    const Rd = rotationFromThrustAndYaw(thrustW, yawDes);
    const R = quatToRotMat(state.quat);

    const maxColl = 4 * spec.maxThrustPerMotorN;
    const collective = clamp(mat3TMulVec(R, thrustW)[2], 0, maxColl);
    const eR = attitudeError(R, Rd);
    const kAtt = 9.5;
    const kRate = 22.0;
    const omegaDes: Vec3 = [-kAtt * eR[0], -kAtt * eR[1], -kAtt * eR[2] + ref.yawRate];

    const [Ix, Iy, Iz] = spec.inertiaKgM2;
    const Iom: Vec3 = [Ix * state.omega[0], Iy * state.omega[1], Iz * state.omega[2]];
    const gyro = v3Cross(state.omega, Iom);
    const momentBody: Vec3 = [
      Ix * kRate * (omegaDes[0] - state.omega[0]) + gyro[0],
      Iy * kRate * (omegaDes[1] - state.omega[1]) + gyro[1],
      Iz * kRate * (omegaDes[2] - state.omega[2]) + gyro[2],
    ];

    return {
      wrench: { forceBody: [0, 0, collective], momentBody },
      solveMs: this.lastSolveMs,
      debug: {
        plannedPathEnu: this.lastNominalPath,
        candidatePathsEnu: this.lastCandidateFan,
      },
      meta: {
        ess: Math.round(this.lastEss),
      },
    };
  }
}
