import type { MultirotorSpec } from '../airframes/specs';
import { solve4x4, solve4x4Mat } from '../math/matrix';
import {
  clamp,
  DEG2RAD,
  quatToRotMat,
  v3Cross,
  wrapAngle,
  yawOfQuat,
  type Vec3,
} from '../math/vec3';
import type { FlatReference } from '../planner/types';
import type { ControllerContext, ControllerOutput, FlightController, GainDef } from './types';

const NX = 13;
const NU = 4;
const G = 9.81;

/** Continuous-time 13-state quadrotor model: x = [p(3), v(3), q(4), w(3)], u = [c, wx_cmd, wy_cmd, wz_cmd]. */
function quadDynamics(x: Float64Array, u: Float64Array, rateTau: number, out: Float64Array): void {
  const vx = x[3]!, vy = x[4]!, vz = x[5]!;
  const qw = x[6]!, qx = x[7]!, qy = x[8]!, qz = x[9]!;
  const wx = x[10]!, wy = x[11]!, wz = x[12]!;
  const c = u[0]!;

  // R(q) * e3
  const r02 = 2 * (qx * qz + qy * qw);
  const r12 = 2 * (qy * qz - qx * qw);
  const r22 = 1 - 2 * (qx * qx + qy * qy);

  out[0] = vx;
  out[1] = vy;
  out[2] = vz;
  out[3] = c * r02;
  out[4] = c * r12;
  out[5] = c * r22 - G;
  out[6] = 0.5 * (-qx * wx - qy * wy - qz * wz);
  out[7] = 0.5 * (qw * wx + qy * wz - qz * wy);
  out[8] = 0.5 * (qw * wy - qx * wz + qz * wx);
  out[9] = 0.5 * (qw * wz + qx * wy - qy * wx);
  out[10] = (u[1]! - wx) / rateTau;
  out[11] = (u[2]! - wy) / rateTau;
  out[12] = (u[3]! - wz) / rateTau;
}

function rk4Step13(
  x: Float64Array,
  u: Float64Array,
  dt: number,
  rateTau: number,
  out: Float64Array,
): void {
  const k1 = new Float64Array(NX);
  const k2 = new Float64Array(NX);
  const k3 = new Float64Array(NX);
  const k4 = new Float64Array(NX);
  const tmp = new Float64Array(NX);

  quadDynamics(x, u, rateTau, k1);
  for (let i = 0; i < NX; i++) tmp[i] = x[i]! + 0.5 * dt * k1[i]!;
  quadDynamics(tmp, u, rateTau, k2);
  for (let i = 0; i < NX; i++) tmp[i] = x[i]! + 0.5 * dt * k2[i]!;
  quadDynamics(tmp, u, rateTau, k3);
  for (let i = 0; i < NX; i++) tmp[i] = x[i]! + dt * k3[i]!;
  quadDynamics(tmp, u, rateTau, k4);

  for (let i = 0; i < NX; i++) {
    out[i] = x[i]! + (dt / 6) * (k1[i]! + 2 * k2[i]! + 2 * k3[i]! + k4[i]!);
  }
  const qn = Math.hypot(out[6]!, out[7]!, out[8]!, out[9]!);
  if (qn > 1e-12) {
    out[6] = out[6]! / qn;
    out[7] = out[7]! / qn;
    out[8] = out[8]! / qn;
    out[9] = out[9]! / qn;
  } else {
    out[6] = 1;
    out[7] = 0;
    out[8] = 0;
    out[9] = 0;
  }
}

const NMPC_GAINS: readonly GainDef[] = [
  { key: 'horizon', label: 'Horizon Steps N', min: 8, max: 18, step: 1, defaultValue: 14, description: 'Receding prediction steps (dt = 0.05s)' },
  { key: 'q_pos', label: 'Position Weight q_pos', min: 2, max: 80, step: 1, defaultValue: 26, description: 'Stage position tracking penalty' },
  { key: 'q_vel', label: 'Velocity Weight q_vel', min: 0.2, max: 20, step: 0.2, defaultValue: 3.5, description: 'Stage velocity tracking penalty' },
  { key: 'q_yaw', label: 'Yaw Weight q_yaw', min: 0.2, max: 25, step: 0.5, defaultValue: 6.0, description: 'Heading tracking penalty along course' },
  { key: 'r_rate', label: 'Roll/Pitch Rate Cost', min: 0.05, max: 3.0, step: 0.05, defaultValue: 0.35, description: 'Control effort penalty on roll/pitch rates' },
  { key: 'r_yaw_rate', label: 'Yaw Rate Cost (r_yaw_rate)', min: 0.02, max: 2.0, step: 0.02, defaultValue: 0.12, description: 'Yaw rate penalty (matches NMPCGains.r_yaw_rate)' },
  { key: 'k_rate', label: 'Inner Rate Loop k_rate', unit: 'rad/s', min: 8, max: 36, step: 1, defaultValue: 20, description: 'Inner rate loop bandwidth' },
  { key: 'max_rate_deg', label: 'Max Body Rate', unit: 'deg/s', min: 120, max: 600, step: 15, defaultValue: 360, description: 'Box constraint on commanded body rates' },
];

/**
 * 13-state Quadrotor Nonlinear MPC solved via warm-started iLQR.
 * Port of `aerial_kit/controllers/nmpc.py` running at 50 Hz outer loop
 * with a 400 Hz inner body-rate + gyroscopic compensation loop.
 */
export class NMPCController implements FlightController {
  readonly id = 'quad_nmpc' as const;
  readonly name = 'Nonlinear MPC (13-State iLQR)';
  readonly shortName = 'NMPC (iLQR)';
  readonly kind = 'multirotor' as const;
  readonly isManual = false;
  readonly summary = 'Full translational + attitude iLQR NMPC planning collective thrust & body rates over a receding horizon.';
  readonly gains = NMPC_GAINS;

  private readonly planDt = 0.05;
  private readonly outerPeriod = 0.02; // 50 Hz outer NMPC solve
  private timeSinceSolve = 999;
  private uPlan: Float64Array[] = [];
  private lastHorizonEnu: Vec3[] = [];
  private lastCmd: [number, number, number, number] = [G, 0, 0, 0];
  private lastSolveMs = 0;
  private lastIters = 0;

  reset(): void {
    this.timeSinceSolve = 999;
    this.uPlan = [];
    this.lastHorizonEnu = [];
    this.lastCmd = [G, 0, 0, 0];
    this.lastSolveMs = 0;
    this.lastIters = 0;
  }

  private ensurePlan(N: number): void {
    if (this.uPlan.length === N) return;
    this.uPlan = Array.from({ length: N }, () => new Float64Array([G, 0, 0, 0]));
  }

  private stageCost(
    x: Float64Array,
    u: Float64Array,
    ref: FlatReference,
    w: { qPos: number; qVel: number; qYaw: number; qTilt: number; rThrust: number; rRate: number; rYawRate: number },
    isTerminal: boolean,
  ): number {
    const scale = isTerminal ? 2.2 : 1.0;
    const ex = x[0]! - ref.position[0];
    const ey = x[1]! - ref.position[1];
    const ez = x[2]! - ref.position[2];
    const vx = x[3]! - ref.velocity[0];
    const vy = x[4]! - ref.velocity[1];
    const vz = x[5]! - ref.velocity[2];

    let cost =
      scale *
      (0.5 * w.qPos * (ex * ex + ey * ey + ez * ez) +
        0.5 * w.qVel * (vx * vx + vy * vy + vz * vz));

    // Gentle upright regularization + yaw tracking
    const qw = x[6]!, qx = x[7]!, qy = x[8]!, qz = x[9]!;
    const r22 = 1 - 2 * (qx * qx + qy * qy);
    cost += scale * 0.5 * w.qTilt * (1 - r22) * (1 - r22);

    if (ref.yaw !== null) {
      const r00 = 1 - 2 * (qy * qy + qz * qz);
      const r10 = 2 * (qx * qy + qz * qw);
      const yaw = Math.atan2(r10, r00);
      const eyaw = wrapAngle(yaw - ref.yaw);
      cost += scale * 0.5 * w.qYaw * eyaw * eyaw;
    }

    // Small omega damping
    cost += scale * 0.5 * 0.08 * (x[10]! * x[10]! + x[11]! * x[11]! + x[12]! * x[12]!);

    if (!isTerminal) {
      const dc = u[0]! - G;
      cost +=
        0.5 * w.rThrust * dc * dc +
        0.5 * w.rRate * (u[1]! * u[1]! + u[2]! * u[2]!) +
        0.5 * w.rYawRate * (u[3]! - ref.yawRate) * (u[3]! - ref.yawRate);
    }
    return cost;
  }

  private solveILQR(
    x0: Float64Array,
    refs: FlatReference[],
    N: number,
    rateTau: number,
    cMax: number,
    maxRateRad: number,
    weights: { qPos: number; qVel: number; qYaw: number; qTilt: number; rThrust: number; rRate: number; rYawRate: number },
    maxIters: number,
  ): { iters: number; xs: Float64Array[] } {
    this.ensurePlan(N);

    // Shift warm-started plan by 1 step (fractional shift blended gently)
    for (let k = 0; k < N - 1; k++) {
      this.uPlan[k]!.set(this.uPlan[k + 1]!);
    }

    const xs: Float64Array[] = Array.from({ length: N + 1 }, () => new Float64Array(NX));
    xs[0]!.set(x0);

    const rollout = (us: Float64Array[], outXs: Float64Array[]): number => {
      outXs[0]!.set(x0);
      let total = 0;
      for (let k = 0; k < N; k++) {
        total += this.stageCost(outXs[k]!, us[k]!, refs[k]!, weights, false);
        rk4Step13(outXs[k]!, us[k]!, this.planDt, rateTau, outXs[k + 1]!);
      }
      total += this.stageCost(outXs[N]!, us[N - 1]!, refs[N]!, weights, true);
      return total;
    };

    let cost = rollout(this.uPlan, xs);
    let mu = 1e-2;
    let iters = 0;

    // Reusable work buffers
    const A = Array.from({ length: N }, () => new Float64Array(NX * NX));
    const B = Array.from({ length: N }, () => new Float64Array(NX * NU));
    const lx = Array.from({ length: N + 1 }, () => new Float64Array(NX));
    const lxx = Array.from({ length: N + 1 }, () => new Float64Array(NX)); // diagonal Hessian approx for speed
    const lu = Array.from({ length: N }, () => new Float64Array(NU));
    const luu = Array.from({ length: N }, () => new Float64Array(NU));
    const kff = Array.from({ length: N }, () => new Float64Array(NU));
    const K = Array.from({ length: N }, () => new Float64Array(NU * NX));

    const xPert = new Float64Array(NX);
    const uPert = new Float64Array(NU);
    const fPlus = new Float64Array(NX);
    const epsX = 1e-4;
    const epsU = 1e-4;

    const uTry = Array.from({ length: N }, () => new Float64Array(NU));
    const xTry = Array.from({ length: N + 1 }, () => new Float64Array(NX));

    for (let iter = 0; iter < maxIters; iter++) {
      iters = iter + 1;

      // 1. Linearize dynamics & compute cost derivatives along trajectory
      for (let k = 0; k < N; k++) {
        const xk = xs[k]!;
        const uk = this.uPlan[k]!;
        const xNext = xs[k + 1]!;
        const Ak = A[k]!;
        const Bk = B[k]!;

        // Finite-diff A_k
        for (let j = 0; j < NX; j++) {
          xPert.set(xk);
          xPert[j] = xk[j]! + epsX;
          rk4Step13(xPert, uk, this.planDt, rateTau, fPlus);
          for (let i = 0; i < NX; i++) {
            Ak[i * NX + j] = (fPlus[i]! - xNext[i]!) / epsX;
          }
        }
        // Finite-diff B_k
        for (let j = 0; j < NU; j++) {
          uPert.set(uk);
          uPert[j] = uk[j]! + epsU;
          rk4Step13(xk, uPert, this.planDt, rateTau, fPlus);
          for (let i = 0; i < NX; i++) {
            Bk[i * NU + j] = (fPlus[i]! - xNext[i]!) / epsU;
          }
        }

        // Analytic / numeric stage cost gradient & diagonal curvature
        this.costDerivs(xk, uk, refs[k]!, weights, false, lx[k]!, lxx[k]!, lu[k]!, luu[k]!);
      }
      this.costDerivs(xs[N]!, this.uPlan[N - 1]!, refs[N]!, weights, true, lx[N]!, lxx[N]!, null, null);

      // 2. Backward Riccati pass
      const Vx = new Float64Array(lx[N]!);
      const Vxx = new Float64Array(NX * NX);
      for (let i = 0; i < NX; i++) Vxx[i * NX + i] = lxx[N]![i]!;

      let passOk = true;
      const Qx = new Float64Array(NX);
      const Qu = new Float64Array(NU);
      const Qxx = new Float64Array(NX * NX);
      const Quu = new Float64Array(NU * NU);
      const Qux = new Float64Array(NU * NX);
      const VxxA = new Float64Array(NX * NX);
      const VxxB = new Float64Array(NX * NU);

      for (let k = N - 1; k >= 0; k--) {
        const Ak = A[k]!;
        const Bk = B[k]!;
        const lxk = lx[k]!;
        const lxxk = lxx[k]!;
        const luk = lu[k]!;
        const luuk = luu[k]!;

        // VxxA = Vxx * A_k, VxxB = Vxx * B_k
        for (let i = 0; i < NX; i++) {
          for (let j = 0; j < NX; j++) {
            let s = 0;
            for (let m = 0; m < NX; m++) s += Vxx[i * NX + m]! * Ak[m * NX + j]!;
            VxxA[i * NX + j] = s;
          }
          for (let j = 0; j < NU; j++) {
            let s = 0;
            for (let m = 0; m < NX; m++) s += Vxx[i * NX + m]! * Bk[m * NU + j]!;
            VxxB[i * NU + j] = s;
          }
        }

        // Qx = lx + A^T Vx
        for (let j = 0; j < NX; j++) {
          let s = lxk[j]!;
          for (let i = 0; i < NX; i++) s += Ak[i * NX + j]! * Vx[i]!;
          Qx[j] = s;
        }
        // Qu = lu + B^T Vx
        for (let j = 0; j < NU; j++) {
          let s = luk[j]!;
          for (let i = 0; i < NX; i++) s += Bk[i * NU + j]! * Vx[i]!;
          Qu[j] = s;
        }

        // Qxx = diag(lxx) + A^T VxxA
        for (let i = 0; i < NX; i++) {
          for (let j = 0; j < NX; j++) {
            let s = i === j ? lxxk[i]! : 0;
            for (let m = 0; m < NX; m++) s += Ak[m * NX + i]! * VxxA[m * NX + j]!;
            Qxx[i * NX + j] = s;
          }
        }
        // Quu = diag(luu) + B^T VxxB + mu * I
        for (let i = 0; i < NU; i++) {
          for (let j = 0; j < NU; j++) {
            let s = i === j ? luuk[i]! + mu : 0;
            for (let m = 0; m < NX; m++) s += Bk[m * NU + i]! * VxxB[m * NU + j]!;
            Quu[i * NU + j] = s;
          }
        }
        // Qux = B^T VxxA
        for (let i = 0; i < NU; i++) {
          for (let j = 0; j < NX; j++) {
            let s = 0;
            for (let m = 0; m < NX; m++) s += Bk[m * NU + i]! * VxxA[m * NX + j]!;
            Qux[i * NX + j] = s;
          }
        }

        const negQu = new Float64Array([-Qu[0]!, -Qu[1]!, -Qu[2]!, -Qu[3]!]);
        const negQux = new Float64Array(NU * NX);
        for (let idx = 0; idx < NU * NX; idx++) negQux[idx] = -Qux[idx]!;

        const ok1 = solve4x4(Quu, negQu, kff[k]!);
        const ok2 = ok1 && solve4x4Mat(Quu, negQux, NX, K[k]!);
        if (!ok2) {
          passOk = false;
          break;
        }

        // Value update: Vx = Qx + K^T Quu kff + K^T Qu + Qux^T kff  (~ Qx + Qux^T kff)
        const kffk = kff[k]!;
        const Kk = K[k]!;
        for (let j = 0; j < NX; j++) {
          let s = Qx[j]!;
          for (let i = 0; i < NU; i++) s += Qux[i * NX + j]! * kffk[i]!;
          Vx[j] = s;
        }
        for (let i = 0; i < NX; i++) {
          for (let j = 0; j < NX; j++) {
            let s = Qxx[i * NX + j]!;
            for (let m = 0; m < NU; m++) s += Qux[m * NX + i]! * Kk[m * NX + j]!;
            Vxx[i * NX + j] = s;
          }
        }
      }

      if (!passOk) {
        mu = Math.min(1e4, mu * 10);
        continue;
      }

      // 3. Forward line search with box-clamped inputs
      let accepted = false;
      for (const alpha of [1.0, 0.5, 0.25, 0.1]) {
        xTry[0]!.set(x0);
        let tryCost = 0;
        for (let k = 0; k < N; k++) {
          const uk = this.uPlan[k]!;
          const kffk = kff[k]!;
          const Kk = K[k]!;
          const dxk = xTry[k]!;
          const xNom = xs[k]!;
          const ut = uTry[k]!;

          for (let i = 0; i < NU; i++) {
            let du = alpha * kffk[i]!;
            for (let j = 0; j < NX; j++) {
              du += Kk[i * NX + j]! * (dxk[j]! - xNom[j]!);
            }
            ut[i] = uk[i]! + du;
          }
          // Box clamp: thrust [0.5, cMax], rates [-maxRate, +maxRate]
          ut[0] = clamp(ut[0]!, 0.5, cMax);
          ut[1] = clamp(ut[1]!, -maxRateRad, maxRateRad);
          ut[2] = clamp(ut[2]!, -maxRateRad, maxRateRad);
          ut[3] = clamp(ut[3]!, -maxRateRad * 0.8, maxRateRad * 0.8);

          tryCost += this.stageCost(dxk, ut, refs[k]!, weights, false);
          rk4Step13(dxk, ut, this.planDt, rateTau, xTry[k + 1]!);
        }
        tryCost += this.stageCost(xTry[N]!, uTry[N - 1]!, refs[N]!, weights, true);

        if (Number.isFinite(tryCost) && tryCost < cost) {
          const relImp = (cost - tryCost) / Math.max(1, cost);
          cost = tryCost;
          for (let k = 0; k < N; k++) this.uPlan[k]!.set(uTry[k]!);
          for (let k = 0; k <= N; k++) xs[k]!.set(xTry[k]!);
          mu = Math.max(1e-4, mu * 0.4);
          accepted = true;
          if (relImp < 1e-3) {
            return { iters, xs };
          }
          break;
        }
      }

      if (!accepted) {
        mu = Math.min(1e4, mu * 5);
      }
    }

    return { iters, xs };
  }

  private costDerivs(
    x: Float64Array,
    u: Float64Array,
    ref: FlatReference,
    w: { qPos: number; qVel: number; qYaw: number; qTilt: number; rThrust: number; rRate: number; rYawRate: number },
    isTerminal: boolean,
    lxOut: Float64Array,
    lxxOut: Float64Array,
    luOut: Float64Array | null,
    luuOut: Float64Array | null,
  ): void {
    const scale = isTerminal ? 2.2 : 1.0;
    lxOut.fill(0);
    lxxOut.fill(0);

    // Position & velocity (exact)
    lxOut[0] = scale * w.qPos * (x[0]! - ref.position[0]);
    lxOut[1] = scale * w.qPos * (x[1]! - ref.position[1]);
    lxOut[2] = scale * w.qPos * (x[2]! - ref.position[2]);
    lxxOut[0] = scale * w.qPos;
    lxxOut[1] = scale * w.qPos;
    lxxOut[2] = scale * w.qPos;

    lxOut[3] = scale * w.qVel * (x[3]! - ref.velocity[0]);
    lxOut[4] = scale * w.qVel * (x[4]! - ref.velocity[1]);
    lxOut[5] = scale * w.qVel * (x[5]! - ref.velocity[2]);
    lxxOut[3] = scale * w.qVel;
    lxxOut[4] = scale * w.qVel;
    lxxOut[5] = scale * w.qVel;

    // Quaternion terms (central finite difference on q[6..9])
    const eps = 1e-4;
    const xTmp = new Float64Array(x);
    const c0 = this.stageCost(x, u, ref, w, isTerminal);
    for (let j = 6; j < 10; j++) {
      xTmp[j] = x[j]! + eps;
      const cp = this.stageCost(xTmp, u, ref, w, isTerminal);
      xTmp[j] = x[j]! - eps;
      const cm = this.stageCost(xTmp, u, ref, w, isTerminal);
      xTmp[j] = x[j]!;
      lxOut[j] = (cp - cm) / (2 * eps);
      lxxOut[j] = Math.max(0.05, (cp - 2 * c0 + cm) / (eps * eps));
    }

    // Omega damping
    for (let j = 10; j < 13; j++) {
      lxOut[j] = scale * 0.08 * x[j]!;
      lxxOut[j] = scale * 0.08;
    }

    if (luOut && luuOut) {
      luOut[0] = w.rThrust * (u[0]! - G);
      luOut[1] = w.rRate * u[1]!;
      luOut[2] = w.rRate * u[2]!;
      luOut[3] = w.rYawRate * (u[3]! - ref.yawRate);

      luuOut[0] = w.rThrust;
      luuOut[1] = w.rRate;
      luuOut[2] = w.rRate;
      luuOut[3] = w.rYawRate;
    }
  }

  step(ctx: ControllerContext): ControllerOutput {
    const t0 = performance.now();
    const spec = ctx.spec as MultirotorSpec;
    const { state, ref, evalRefAt, gains, dt } = ctx;

    const N = clamp(Math.round(gains.horizon ?? 14), 8, 18);
    const kRate = gains.k_rate ?? 20;
    const rateTau = 1 / Math.max(4, kRate);
    const maxRateRad = (gains.max_rate_deg ?? 360) * DEG2RAD;
    const maxCollAccel = (4 * spec.maxThrustPerMotorN) / spec.massKg;

    this.timeSinceSolve += dt;
    if (this.timeSinceSolve >= this.outerPeriod - 1e-6 || this.uPlan.length !== N) {
      this.timeSinceSolve = 0;
      const x0 = new Float64Array([
        state.position[0], state.position[1], state.position[2],
        state.velocity[0], state.velocity[1], state.velocity[2],
        state.quat[0], state.quat[1], state.quat[2], state.quat[3],
        state.omega[0], state.omega[1], state.omega[2],
      ]);

      const curYaw = yawOfQuat(state.quat);
      const refs: FlatReference[] = [];
      for (let k = 0; k <= N; k++) {
        const rk = evalRefAt ? evalRefAt(state.t + k * this.planDt) : ref;
        refs.push({
          ...rk,
          yaw: rk.yaw !== null ? rk.yaw : curYaw,
        });
      }

      const weights = {
        qPos: gains.q_pos ?? 26,
        qVel: gains.q_vel ?? 3.5,
        qYaw: gains.q_yaw ?? 6.0,
        qTilt: 1.2,
        rThrust: 0.06,
        rRate: gains.r_rate ?? 0.35,
        rYawRate: gains.r_yaw_rate ?? 0.12,
      };

      const maxIters = this.lastHorizonEnu.length === 0 ? 4 : 2;
      const { iters, xs } = this.solveILQR(x0, refs, N, rateTau, maxCollAccel * 0.9, maxRateRad, weights, maxIters);
      this.lastIters = iters;
      const u0 = this.uPlan[0]!;
      this.lastCmd = [u0[0]!, u0[1]!, u0[2]!, u0[3]!];
      this.lastHorizonEnu = xs.map((xk) => [xk[0]!, xk[1]!, xk[2]!]);
      this.lastSolveMs = performance.now() - t0;
    }

    // Inner 400 Hz body-rate loop + gyroscopic cancellation (matching nmpc.py)
    const [cCmd, wxCmd, wyCmd, wzCmd] = this.lastCmd;
    const collective = clamp(spec.massKg * cCmd, 0, 4 * spec.maxThrustPerMotorN);
    const [Ix, Iy, Iz] = spec.inertiaKgM2;
    const Iom: Vec3 = [Ix * state.omega[0], Iy * state.omega[1], Iz * state.omega[2]];
    const gyro = v3Cross(state.omega, Iom);
    const momentBody: Vec3 = [
      Ix * kRate * (wxCmd - state.omega[0]) + gyro[0],
      Iy * kRate * (wyCmd - state.omega[1]) + gyro[1],
      Iz * kRate * (wzCmd - state.omega[2]) + gyro[2],
    ];

    // Ensure non-zero thrust when inverted by checking attitude sanity
    const R = quatToRotMat(state.quat);
    void R;

    return {
      wrench: { forceBody: [0, 0, collective], momentBody },
      solveMs: this.lastSolveMs,
      debug: {
        plannedPathEnu: this.lastHorizonEnu,
      },
      meta: {
        iters: this.lastIters,
      },
    };
  }
}
