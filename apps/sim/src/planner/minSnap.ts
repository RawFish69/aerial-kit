import { solveLinearSystem } from '../math/matrix';
import type { Vec3 } from '../math/vec3';
import type { FlatReference } from './types';

const ORDER = 7;
const NC = ORDER + 1;

function factorial(n: number): number {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
}

function basisRow(tau: number, r: number): Float64Array {
  const row = new Float64Array(NC);
  for (let k = r; k < NC; k++) {
    const coeff = factorial(k) / factorial(k - r);
    row[k] = coeff * Math.pow(tau, k - r);
  }
  return row;
}

function buildSnapGram(): Float64Array {
  const Q = new Float64Array(NC * NC);
  const d4 = new Float64Array(NC);
  for (let k = 4; k < NC; k++) {
    d4[k] = factorial(k) / factorial(k - 4);
  }
  for (let k = 4; k < NC; k++) {
    for (let m = 4; m < NC; m++) {
      Q[k * NC + m] = (d4[k]! * d4[m]!) / (k + m - 7);
    }
  }
  return Q;
}

const Q_TAU = buildSnapGram();

export interface TrajectoryLimits {
  vMax: number;
  aMax: number;
  jMax?: number;
}

/**
 * Piecewise 7th-order Minimum-Snap trajectory (Mellinger & Kumar, 2011).
 * Port of `aerial_kit/trajectory/min_snap.py:MinSnapTrajectory`.
 *
 * Supports:
 * - Exact interpolation through every waypoint with C^4 interior continuity
 * - Periodic closed loops
 * - Open point-to-point missions starting seamlessly from the aircraft's live velocity (`startVel`)
 * - Optional end-of-path loiter orbit for fixed-wing click-to-fly goals
 */
export class MinSnapTrajectory {
  readonly waypoints: readonly Vec3[];
  readonly closedLoop: boolean;
  readonly durations: number[];
  readonly cumTimes: number[];
  readonly totalTime: number;
  readonly endLoiterRadiusM: number;
  readonly endLoiterSpeedMps: number;
  private readonly coeffs: [Float64Array, Float64Array, Float64Array];

  private constructor(
    waypoints: readonly Vec3[],
    closedLoop: boolean,
    durations: number[],
    coeffs: [Float64Array, Float64Array, Float64Array],
    endLoiterRadiusM = 0,
    endLoiterSpeedMps = 16,
  ) {
    this.waypoints = waypoints;
    this.closedLoop = closedLoop;
    this.durations = durations;
    this.cumTimes = [0];
    let acc = 0;
    for (const d of durations) {
      acc += d;
      this.cumTimes.push(acc);
    }
    this.totalTime = acc;
    this.coeffs = coeffs;
    this.endLoiterRadiusM = endLoiterRadiusM;
    this.endLoiterSpeedMps = endLoiterSpeedMps;
  }

  static build(
    rawWaypoints: readonly Vec3[],
    limits: TrajectoryLimits,
    closedLoop = false,
    options?: {
      startVel?: Vec3;
      endLoiterRadiusM?: number;
      endLoiterSpeedMps?: number;
    },
  ): MinSnapTrajectory {
    const pts: Vec3[] = [];
    for (const p of rawWaypoints) {
      const prev = pts[pts.length - 1];
      if (!prev || Math.hypot(p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]) > 0.08) {
        pts.push([p[0], p[1], p[2]]);
      }
    }
    if (closedLoop && pts.length >= 2) {
      const first = pts[0]!;
      const last = pts[pts.length - 1]!;
      if (Math.hypot(last[0] - first[0], last[1] - first[1], last[2] - first[2]) > 0.08) {
        pts.push([first[0], first[1], first[2]]);
      }
    }

    const loiterR = options?.endLoiterRadiusM ?? 0;
    const loiterV = options?.endLoiterSpeedMps ?? Math.max(12, limits.vMax);
    const startVel: Vec3 = options?.startVel ?? [0, 0, 0];

    if (pts.length < 2) {
      const p0: Vec3 = pts[0] ?? [0, 0, 4];
      const zx = new Float64Array(NC);
      zx[0] = p0[0];
      const zy = new Float64Array(NC);
      zy[0] = p0[1];
      const zz = new Float64Array(NC);
      zz[0] = p0[2];
      return new MinSnapTrajectory([p0, p0], closedLoop, [1.0], [zx, zy, zz], loiterR, loiterV);
    }

    const nSeg = pts.length - 1;
    const vMax = Math.max(1.0, limits.vMax);
    const aMax = Math.max(1.0, limits.aMax);

    const durations: number[] = [];
    for (let i = 0; i < nSeg; i++) {
      const a = pts[i]!;
      const b = pts[i + 1]!;
      const dist = Math.max(0.25, Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]));
      durations.push(Math.max(0.35, (dist / vMax) * 1.35));
    }

    let coeffs = MinSnapTrajectory.solveKKT(pts, durations, closedLoop, startVel);
    let traj = new MinSnapTrajectory(pts, closedLoop, durations, coeffs, loiterR, loiterV);

    const { maxV, maxA } = traj.peakDerivatives();
    const scaleV = maxV > 1e-6 ? maxV / vMax : 1.0;
    const scaleA = maxA > 1e-6 ? Math.sqrt(maxA / aMax) : 1.0;
    const timeScale = Math.max(0.45, Math.min(8.0, Math.max(scaleV, scaleA)));
    if (Math.abs(timeScale - 1.0) > 0.04) {
      const scaledDur = durations.map((d) => Math.max(0.22, d * timeScale));
      coeffs = MinSnapTrajectory.solveKKT(pts, scaledDur, closedLoop, startVel);
      traj = new MinSnapTrajectory(pts, closedLoop, scaledDur, coeffs, loiterR, loiterV);
    }

    return traj;
  }

  private static solveKKT(
    pts: readonly Vec3[],
    durations: readonly number[],
    closedLoop: boolean,
    startVel: Vec3,
  ): [Float64Array, Float64Array, Float64Array] {
    const M = durations.length;
    const nVars = M * NC;
    const rows: { entries: [number, number][]; rhs: [number, number, number] }[] = [];

    const r0At0 = basisRow(0, 0);
    const r0At1 = basisRow(1, 0);
    for (let s = 0; s < M; s++) {
      const eStart: [number, number][] = [];
      const eEnd: [number, number][] = [];
      for (let k = 0; k < NC; k++) {
        if (r0At0[k] !== 0) eStart.push([s * NC + k, r0At0[k]!]);
        if (r0At1[k] !== 0) eEnd.push([s * NC + k, r0At1[k]!]);
      }
      rows.push({ entries: eStart, rhs: [pts[s]![0], pts[s]![1], pts[s]![2]] });
      rows.push({ entries: eEnd, rhs: [pts[s + 1]![0], pts[s + 1]![1], pts[s + 1]![2]] });
    }

    for (let s = 0; s < M - 1; s++) {
      const Ts = durations[s]!;
      const Tn = durations[s + 1]!;
      for (let r = 1; r <= 4; r++) {
        const b1 = basisRow(1, r);
        const b0 = basisRow(0, r);
        const invTs = 1 / Math.pow(Ts, r);
        const invTn = 1 / Math.pow(Tn, r);
        const entries: [number, number][] = [];
        for (let k = 0; k < NC; k++) {
          if (b1[k] !== 0) entries.push([s * NC + k, b1[k]! * invTs]);
          if (b0[k] !== 0) entries.push([(s + 1) * NC + k, -b0[k]! * invTn]);
        }
        rows.push({ entries, rhs: [0, 0, 0] });
      }
    }

    if (closedLoop && M >= 2) {
      const Tlast = durations[M - 1]!;
      const Tfirst = durations[0]!;
      for (let r = 1; r <= 4; r++) {
        const b1 = basisRow(1, r);
        const b0 = basisRow(0, r);
        const invTl = 1 / Math.pow(Tlast, r);
        const invTf = 1 / Math.pow(Tfirst, r);
        const entries: [number, number][] = [];
        for (let k = 0; k < NC; k++) {
          if (b1[k] !== 0) entries.push([(M - 1) * NC + k, b1[k]! * invTl]);
          if (b0[k] !== 0) entries.push([0 * NC + k, -b0[k]! * invTf]);
        }
        rows.push({ entries, rhs: [0, 0, 0] });
      }
    } else {
      const T0 = durations[0]!;
      const Tm = durations[M - 1]!;
      for (let r = 1; r <= 3; r++) {
        const b0 = basisRow(0, r);
        const invT0 = 1 / Math.pow(T0, r);
        const e0: [number, number][] = [];
        for (let k = 0; k < NC; k++) {
          if (b0[k] !== 0) e0.push([k, b0[k]! * invT0]);
        }
        rows.push({
          entries: e0,
          rhs: r === 1 ? [startVel[0], startVel[1], startVel[2]] : [0, 0, 0],
        });

        const b1 = basisRow(1, r);
        const invTm = 1 / Math.pow(Tm, r);
        const e1: [number, number][] = [];
        for (let k = 0; k < NC; k++) {
          if (b1[k] !== 0) e1.push([(M - 1) * NC + k, b1[k]! * invTm]);
        }
        rows.push({ entries: e1, rhs: [0, 0, 0] });
      }
    }

    const nCons = rows.length;
    const dim = nVars + nCons;
    const KKT = new Float64Array(dim * dim);

    for (let s = 0; s < M; s++) {
      const invT7 = 1 / Math.pow(durations[s]!, 7);
      const off = s * NC;
      for (let i = 0; i < NC; i++) {
        for (let j = 0; j < NC; j++) {
          KKT[(off + i) * dim + (off + j)] = Q_TAU[i * NC + j]! * invT7;
        }
        KKT[(off + i) * dim + (off + i)] = KKT[(off + i) * dim + (off + i)]! + 1e-9;
      }
    }

    for (let r = 0; r < nCons; r++) {
      const row = rows[r]!;
      const kRow = nVars + r;
      for (const [col, val] of row.entries) {
        KKT[kRow * dim + col] = val;
        KKT[col * dim + kRow] = val;
      }
    }

    const out: [Float64Array, Float64Array, Float64Array] = [
      new Float64Array(nVars),
      new Float64Array(nVars),
      new Float64Array(nVars),
    ];

    for (let axis = 0; axis < 3; axis++) {
      const rhs = new Float64Array(dim);
      for (let r = 0; r < nCons; r++) {
        rhs[nVars + r] = rows[r]!.rhs[axis]!;
      }
      const sol = solveLinearSystem(KKT, rhs, dim);
      out[axis]!.set(sol.subarray(0, nVars));
    }
    return out;
  }

  private evalDeriv(tIn: number, order: number): Vec3 {
    if (this.totalTime <= 1e-9) {
      return order === 0
        ? [this.waypoints[0]![0], this.waypoints[0]![1], this.waypoints[0]![2]]
        : [0, 0, 0];
    }

    let t = tIn;
    if (this.closedLoop) {
      t = ((t % this.totalTime) + this.totalTime) % this.totalTime;
    } else {
      t = Math.max(0, Math.min(this.totalTime, t));
    }

    let seg = this.durations.length - 1;
    for (let i = 0; i < this.durations.length; i++) {
      if (t <= this.cumTimes[i + 1]! + 1e-12) {
        seg = i;
        break;
      }
    }
    const T = this.durations[seg]!;
    const tau = Math.max(0, Math.min(1, (t - this.cumTimes[seg]!) / T));
    const b = basisRow(tau, order);
    const invTr = 1 / Math.pow(T, order);
    const off = seg * NC;

    const res: Vec3 = [0, 0, 0];
    for (let axis = 0; axis < 3; axis++) {
      const c = this.coeffs[axis]!;
      let sum = 0;
      for (let k = order; k < NC; k++) {
        sum += b[k]! * c[off + k]!;
      }
      res[axis] = sum * invTr;
    }
    return res;
  }

  flatReference(t: number, alignYaw = true): FlatReference {
    // Fixed-wing click-to-fly loiter orbit once past end of open path
    if (!this.closedLoop && this.endLoiterRadiusM > 1 && t > this.totalTime) {
      const end = this.waypoints[this.waypoints.length - 1]!;
      const omega = this.endLoiterSpeedMps / this.endLoiterRadiusM;
      const theta = (t - this.totalTime) * omega;
      const r = this.endLoiterRadiusM;
      const pos: Vec3 = [end[0] + r * Math.cos(theta), end[1] + r * Math.sin(theta), end[2]];
      const vel: Vec3 = [-r * omega * Math.sin(theta), r * omega * Math.cos(theta), 0];
      const acc: Vec3 = [-r * omega * omega * Math.cos(theta), -r * omega * omega * Math.sin(theta), 0];
      return {
        position: pos,
        velocity: vel,
        acceleration: acc,
        jerk: [0, 0, 0],
        yaw: alignYaw ? Math.atan2(vel[1], vel[0]) : null,
        yawRate: omega,
      };
    }

    const position = this.evalDeriv(t, 0);
    const velocity = this.evalDeriv(t, 1);
    const acceleration = this.evalDeriv(t, 2);
    const jerk = this.evalDeriv(t, 3);

    let yaw: number | null = null;
    let yawRate = 0;
    if (alignYaw) {
      const horizSq = velocity[0] * velocity[0] + velocity[1] * velocity[1];
      if (horizSq > 0.25) {
        yaw = Math.atan2(velocity[1], velocity[0]);
        yawRate = (velocity[0] * acceleration[1] - velocity[1] * acceleration[0]) / horizSq;
        yawRate = Math.max(-3.5, Math.min(3.5, yawRate));
      } else {
        const ahead = this.evalDeriv(t + 0.35, 0);
        const dx = ahead[0] - position[0];
        const dy = ahead[1] - position[1];
        if (dx * dx + dy * dy > 0.04) {
          yaw = Math.atan2(dy, dx);
        }
      }
    }

    return { position, velocity, acceleration, jerk, yaw, yawRate };
  }

  peakDerivatives(samplesPerSeg = 20): { maxV: number; maxA: number } {
    let maxV = 0;
    let maxA = 0;
    const totalSamples = Math.max(10, this.durations.length * samplesPerSeg);
    for (let i = 0; i <= totalSamples; i++) {
      const t = (i / totalSamples) * this.totalTime;
      const v = this.evalDeriv(t, 1);
      const a = this.evalDeriv(t, 2);
      const vn = Math.hypot(v[0], v[1], v[2]);
      const an = Math.hypot(a[0], a[1], a[2]);
      if (vn > maxV) maxV = vn;
      if (an > maxA) maxA = an;
    }
    return { maxV, maxA };
  }

  samplePolyline(numPoints = 180): Vec3[] {
    const pts: Vec3[] = [];
    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * this.totalTime;
      pts.push(this.evalDeriv(t, 0));
    }
    return pts;
  }
}
