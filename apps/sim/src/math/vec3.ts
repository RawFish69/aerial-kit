/**
 * Lightweight 3D vector, quaternion (w-first), and 3x3 rotation matrix utilities.
 *
 * Conventions:
 * - World frame: ENU (+X East, +Y North, +Z Up)
 * - Multirotor body: FLU (+X forward, +Y left, +Z up)
 * - Fixed-wing body: FRD (+X forward, +Y right, +Z down)
 * - Quaternions: [w, x, y, z] mapping body -> world (R_world_from_body).
 */

export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number]; // [w, x, y, z]
export type Mat3 = [
  number, number, number,
  number, number, number,
  number, number, number,
];

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}

export function wrapAngle(rad: number): number {
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export function v3(x = 0, y = 0, z = 0): Vec3 {
  return [x, y, z];
}

export function v3Copy(a: readonly [number, number, number]): Vec3 {
  return [a[0], a[1], a[2]];
}

export function v3Add(a: readonly [number, number, number], b: readonly [number, number, number]): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function v3Sub(a: readonly [number, number, number], b: readonly [number, number, number]): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function v3Scale(a: readonly [number, number, number], s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function v3AddScaled(
  a: readonly [number, number, number],
  b: readonly [number, number, number],
  s: number,
): Vec3 {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
}

export function v3Dot(a: readonly [number, number, number], b: readonly [number, number, number]): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function v3Cross(a: readonly [number, number, number], b: readonly [number, number, number]): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function v3Norm(a: readonly [number, number, number]): number {
  return Math.hypot(a[0], a[1], a[2]);
}

export function v3NormSq(a: readonly [number, number, number]): number {
  return a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
}

export function v3Normalize(a: readonly [number, number, number]): Vec3 {
  const n = Math.hypot(a[0], a[1], a[2]);
  return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 0];
}

export function qNormalize(q: readonly [number, number, number, number]): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < 1e-12) return [1, 0, 0, 0];
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

export function qMul(
  a: readonly [number, number, number, number],
  b: readonly [number, number, number, number],
): Quat {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}

export function qDeriv(
  q: readonly [number, number, number, number],
  omegaBody: readonly [number, number, number],
): Quat {
  const [w, x, y, z] = q;
  const [p, qRate, r] = omegaBody;
  return [
    0.5 * (-x * p - y * qRate - z * r),
    0.5 * (w * p + y * r - z * qRate),
    0.5 * (w * qRate - x * r + z * p),
    0.5 * (w * r + x * qRate - y * p),
  ];
}

export function qIntegrate(
  q: readonly [number, number, number, number],
  omegaBody: readonly [number, number, number],
  dt: number,
): Quat {
  const dq = qDeriv(q, omegaBody);
  return qNormalize([
    q[0] + dt * dq[0],
    q[1] + dt * dq[1],
    q[2] + dt * dq[2],
    q[3] + dt * dq[3],
  ]);
}

/** Rotation matrix R (row-major 3x3) mapping body -> world for w-first quaternion. */
export function quatToRotMat(q: readonly [number, number, number, number]): Mat3 {
  const [w, x, y, z] = q;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
  ];
}

/** Row-major 3x3 rotation matrix to w-first unit quaternion (Shepperd's method). */
export function rotMatToQuat(R: Mat3): Quat {
  const r00 = R[0], r01 = R[1], r02 = R[2];
  const r10 = R[3], r11 = R[4], r12 = R[5];
  const r20 = R[6], r21 = R[7], r22 = R[8];
  const tr = r00 + r11 + r22;
  let w: number, x: number, y: number, z: number;
  if (tr > 0) {
    const s = 2 * Math.sqrt(tr + 1);
    w = 0.25 * s;
    x = (r21 - r12) / s;
    y = (r02 - r20) / s;
    z = (r10 - r01) / s;
  } else if (r00 > r11 && r00 > r22) {
    const s = 2 * Math.sqrt(1 + r00 - r11 - r22);
    w = (r21 - r12) / s;
    x = 0.25 * s;
    y = (r01 + r10) / s;
    z = (r02 + r20) / s;
  } else if (r11 > r22) {
    const s = 2 * Math.sqrt(1 + r11 - r00 - r22);
    w = (r02 - r20) / s;
    x = (r01 + r10) / s;
    y = 0.25 * s;
    z = (r12 + r21) / s;
  } else {
    const s = 2 * Math.sqrt(1 + r22 - r00 - r11);
    w = (r10 - r01) / s;
    x = (r02 + r20) / s;
    y = (r12 + r21) / s;
    z = 0.25 * s;
  }
  return qNormalize([w, x, y, z]);
}

export function mat3MulVec(R: Mat3, v: readonly [number, number, number]): Vec3 {
  return [
    R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
    R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
    R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
  ];
}

export function mat3TMulVec(R: Mat3, v: readonly [number, number, number]): Vec3 {
  return [
    R[0] * v[0] + R[3] * v[1] + R[6] * v[2],
    R[1] * v[0] + R[4] * v[1] + R[7] * v[2],
    R[2] * v[0] + R[5] * v[1] + R[8] * v[2],
  ];
}

export function mat3Mul(A: Mat3, B: Mat3): Mat3 {
  return [
    A[0] * B[0] + A[1] * B[3] + A[2] * B[6],
    A[0] * B[1] + A[1] * B[4] + A[2] * B[7],
    A[0] * B[2] + A[1] * B[5] + A[2] * B[8],
    A[3] * B[0] + A[4] * B[3] + A[5] * B[6],
    A[3] * B[1] + A[4] * B[4] + A[5] * B[7],
    A[3] * B[2] + A[4] * B[5] + A[5] * B[8],
    A[6] * B[0] + A[7] * B[3] + A[8] * B[6],
    A[6] * B[1] + A[7] * B[4] + A[8] * B[7],
    A[6] * B[2] + A[7] * B[5] + A[8] * B[8],
  ];
}

export function mat3T(A: Mat3): Mat3 {
  return [
    A[0], A[3], A[6],
    A[1], A[4], A[7],
    A[2], A[5], A[8],
  ];
}

/** Body-FLU -> World-ENU level quaternion at heading (rad CCW from +X East). */
export function levelFluQuat(headingRad = 0): Quat {
  const half = 0.5 * headingRad;
  return [Math.cos(half), 0, 0, Math.sin(half)];
}

/**
 * Body-FRD -> World-ENU level quaternion at heading (rad CCW from +X East).
 * Matches `aerial_kit/dynamics/fixed_wing.py:level_attitude_quat`.
 */
export function levelFrdQuat(headingRad = 0): Quat {
  const half = 0.5 * headingRad;
  return [0, Math.cos(half), Math.sin(half), 0];
}

/** Heading angle (rad CCW from +X East) of body +X projected onto world XY. */
export function yawOfQuat(q: readonly [number, number, number, number]): number {
  const R = quatToRotMat(q);
  return Math.atan2(R[3], R[0]);
}

/**
 * Extract (roll, pitch, yaw) in rad for display/HUD.
 * - For FLU: positive roll = right wing down (+x_body rotation), positive pitch = nose down (+y_body rotation? Note: in FLU, +Y is left, so right-hand rule around +Y is nose DOWN! For HUD convention we return pitch > 0 = nose UP, roll > 0 = right bank).
 * - For FRD: body +X forward, +Y right, +Z down -> pitch > 0 = nose UP, roll > 0 = right bank.
 */
export function hudAngles(
  q: readonly [number, number, number, number],
  frame: 'flu' | 'frd',
): { roll: number; pitch: number; yaw: number } {
  const R = quatToRotMat(q);
  // Body forward axis in ENU world
  const fwdX = R[0], fwdY = R[3], fwdZ = R[6];
  const pitch = Math.asin(clamp(fwdZ, -1, 1));
  const yaw = Math.atan2(fwdY, fwdX);
  // Body right axis in ENU world
  const rightZ = frame === 'frd' ? R[7] : -R[7];
  // Body up axis in ENU world
  const upZ = frame === 'frd' ? -R[8] : R[8];
  const roll = Math.atan2(-rightZ, upZ);
  return { roll, pitch, yaw };
}

/** Convert world ENU position to Three.js (+X East, +Y Up, -Z North). */
export function enuToThree(p: readonly [number, number, number]): Vec3 {
  return [p[0], p[2], -p[1]];
}

/** Convert Three.js world position back to ENU. */
export function threeToEnu(p: readonly [number, number, number]): Vec3 {
  return [p[0], -p[2], p[1]];
}

/**
 * Maps a body->ENU quaternion into a Three.js world quaternion for a mesh whose
 * local coordinates were built via `toThreeCoords(..., frame)` (local -Z = nose, +Y = up).
 */
export function bodyQuatToThreeMat3(
  qEnuFromBody: readonly [number, number, number, number],
  frame: 'flu' | 'frd',
): Mat3 {
  const R = quatToRotMat(qEnuFromBody);
  // T_three_from_enu: (x, y, z) -> (x, z, -y)
  const T_te: Mat3 = [
    1, 0, 0,
    0, 0, 1,
    0, -1, 0,
  ];
  // T_body_from_localThree: inverse of toThreeCoords
  // FLU: toThree(x,y,z) = (-y, z, -x) => inverse(lx, ly, lz) = (-lz, -lx, ly)
  // FRD: toThree(x,y,z) = (y, -z, -x) => inverse(lx, ly, lz) = (-lz, lx, -ly)
  const T_bl: Mat3 =
    frame === 'flu'
      ? [
          0, 0, -1,
          -1, 0, 0,
          0, 1, 0,
        ]
      : [
          0, 0, -1,
          1, 0, 0,
          0, -1, 0,
        ];
  return mat3Mul(T_te, mat3Mul(R, T_bl));
}
