// Orientation maths for the IMU bench tool. Pure functions, no DOM and no
// three.js, so `node orient_math.test.mjs` can check every claim the page makes.
//
// Conventions, each one stated once and checked in the tests:
//
//   sensor frame   the chip's own x, y, z: right-handed, z out of the face the
//                  chip is soldered on (the datasheet's drawing).
//   body frame     FRD: x forward, y right, z down (src/core/flight/ak_types.h,
//                  contract C1).
//   world          NED: x north, y east, z down.
//   specific force what an accelerometer measures: +1 g on the axis that points
//                  UP when the board sits still. A real chip reports this.
//   gravity dir    the unit vector pointing DOWN. The firmware's estimator reads
//                  its `accel` field as this (z = +1 level, because z is down),
//                  which is the NEGATIVE of specific force. See
//                  src/core/flight/ak_estimator.c est_body_up().
//
// Matrices are row-major [[a,b,c],[d,e,f],[g,h,i]]; quaternions are [w,x,y,z].

export const D2R = Math.PI / 180;
export const R2D = 180 / Math.PI;

// ---- vectors and matrices ---------------------------------------------------

export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a) => Math.hypot(a[0], a[1], a[2]);
export const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const neg = (a) => [-a[0], -a[1], -a[2]];
export function unit(a) {
  const n = norm(a);
  return n > 1e-12 ? scale(a, 1 / n) : [0, 0, 0];
}
export const angleBetweenDeg = (a, b) =>
  Math.atan2(norm(cross(a, b)), dot(a, b)) * R2D;

export const IDENTITY = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];
export const matVec = (m, v) => [dot(m[0], v), dot(m[1], v), dot(m[2], v)];
export const transpose = (m) => [
  [m[0][0], m[1][0], m[2][0]],
  [m[0][1], m[1][1], m[2][1]],
  [m[0][2], m[1][2], m[2][2]],
];
export function matMul(a, b) {
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
  return out;
}
export const det3 = (m) =>
  m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
  m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
  m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);

export const rotX = (a) => [
  [1, 0, 0],
  [0, Math.cos(a), -Math.sin(a)],
  [0, Math.sin(a), Math.cos(a)],
];
export const rotY = (a) => [
  [Math.cos(a), 0, Math.sin(a)],
  [0, 1, 0],
  [-Math.sin(a), 0, Math.cos(a)],
];
export const rotZ = (a) => [
  [Math.cos(a), -Math.sin(a), 0],
  [Math.sin(a), Math.cos(a), 0],
  [0, 0, 1],
];

// ---- the firmware's alignment, as written in ak_align.c ---------------------

/** R = Rz(yaw) * Ry(pitch) * Rx(roll), the matrix `ak_align_set` builds. It is
 *  applied to the accelerometer and the gyro alike: aligned = R * sensor. */
export function alignMatrix(rollDeg, pitchDeg, yawDeg) {
  const cr = Math.cos(rollDeg * D2R), sr = Math.sin(rollDeg * D2R);
  const cp = Math.cos(pitchDeg * D2R), sp = Math.sin(pitchDeg * D2R);
  const cy = Math.cos(yawDeg * D2R), sy = Math.sin(yawDeg * D2R);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

/** The inverse of alignMatrix: the three angles (degrees) that build `R`. */
export function anglesFromMatrix(R) {
  const pitch = -Math.asin(Math.max(-1, Math.min(1, R[2][0])));
  let roll, yaw;
  if (Math.abs(R[2][0]) > 0.999999) {
    // Gimbal lock: roll and yaw are not separable, so put it all in yaw.
    roll = 0;
    yaw = Math.atan2(-R[0][1], R[1][1]);
  } else {
    roll = Math.atan2(R[2][1], R[2][2]);
    yaw = Math.atan2(R[1][0], R[0][0]);
  }
  // -180 and +180 are the same angle; show the positive one, and no negative zero.
  const clean = (rad) => {
    const d = rad * R2D;
    return Math.abs(Math.abs(d) - 180) < 1e-9 ? 180 : d + 0;
  };
  return { roll: clean(roll), pitch: pitch * R2D + 0, yaw: clean(yaw) };
}

/** Body (FRD) to NED for the firmware's own roll, pitch, yaw (degrees): the
 *  standard aerospace rotation Rz(yaw) Ry(pitch) Rx(roll). Pitch positive is
 *  nose up, roll positive is right wing down, yaw positive is nose right. */
export function bodyToNed(rollDeg, pitchDeg, yawDeg) {
  return matMul(rotZ(yawDeg * D2R), matMul(rotY(pitchDeg * D2R), rotX(rollDeg * D2R)));
}

/** Roll, pitch, yaw (degrees) out of a body-to-NED matrix, the same three
 *  expressions the firmware's estimator uses. */
export function anglesFromBodyToNed(R) {
  return {
    roll: Math.atan2(R[2][1], R[2][2]) * R2D,
    pitch: -Math.asin(Math.max(-1, Math.min(1, R[2][0]))) * R2D,
    yaw: Math.atan2(R[1][0], R[0][0]) * R2D,
  };
}

// ---- quaternions -------------------------------------------------------------

export function quatMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
export function quatNormalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  return n > 1e-12 ? [q[0] / n, q[1] / n, q[2] / n, q[3] / n] : [1, 0, 0, 0];
}
export function matFromQuat(q) {
  const [w, x, y, z] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}
export function quatFromMat(m) {
  const t = m[0][0] + m[1][1] + m[2][2];
  let w, x, y, z;
  if (t > 0) {
    const s = Math.sqrt(t + 1) * 2;
    w = 0.25 * s;
    x = (m[2][1] - m[1][2]) / s;
    y = (m[0][2] - m[2][0]) / s;
    z = (m[1][0] - m[0][1]) / s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    const s = Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2;
    w = (m[2][1] - m[1][2]) / s;
    x = 0.25 * s;
    y = (m[0][1] + m[1][0]) / s;
    z = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    const s = Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2;
    w = (m[0][2] - m[2][0]) / s;
    x = (m[0][1] + m[1][0]) / s;
    y = 0.25 * s;
    z = (m[1][2] + m[2][1]) / s;
  } else {
    const s = Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2;
    w = (m[1][0] - m[0][1]) / s;
    x = (m[0][2] + m[2][0]) / s;
    y = (m[1][2] + m[2][1]) / s;
    z = 0.25 * s;
  }
  return quatNormalize([w, x, y, z]);
}

// ---- NED to the scene --------------------------------------------------------

/** NED (north, east, down) to three.js world (x right, y up, z toward the
 *  viewer): a viewer standing south of the board, looking north. */
export const NED_TO_SCENE = [
  [0, 1, 0],
  [0, 0, -1],
  [-1, 0, 0],
];

/** The matrix to give a mesh whose local axes are the SENSOR axes, so that it
 *  sits in the scene the way the sensor sits in the world. */
export const sensorMeshMatrix = (R_ned_from_sensor) =>
  matMul(NED_TO_SCENE, R_ned_from_sensor);

// ---- an orientation estimate that does not use the firmware -------------------

/**
 * Mahony-style complementary filter on a RAW chip's gyro and accelerometer.
 *
 * It is written against physics, not against the firmware's conventions: the
 * accelerometer is converted from specific force to the gravity direction first,
 * and the state is the rotation from the SENSOR frame to NED. A board lying
 * still, face up, reads roll 0 and pitch 0 for a sensor whose z points up.
 *
 * The page reads the aligned samples the firmware reports and undoes the
 * firmware's alignment, so this sees what the chip saw.
 */
export class PhysicalFilter {
  constructor({ kp = 3.0, ki = 0.02 } = {}) {
    this.kp = kp;
    this.ki = ki;
    this.q = null; // sensor -> NED
    this.integral = [0, 0, 0];
    this.updates = 0;
  }

  static downInSensor(q) {
    const [w, x, y, z] = q;
    return [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
  }

  /** `gyro` rad/s about the chip's axes, `specificForce` in g (any scale). */
  update(gyro, specificForce, dt) {
    const g = unit(neg(specificForce)); // gravity direction, in the sensor frame
    if (this.q === null) {
      if (norm(specificForce) < 0.5) return;
      // Level the first sample: yaw is arbitrary, so it starts at zero.
      const roll = Math.atan2(g[1], g[2]);
      const pitch = Math.atan2(-g[0], Math.hypot(g[1], g[2]));
      this.q = quatFromMat(matMul(rotY(pitch), rotX(roll)));
      return;
    }
    let w = gyro;
    const mag = norm(specificForce);
    if (mag > 0.7 && mag < 1.3) {
      const e = cross(g, PhysicalFilter.downInSensor(this.q));
      this.integral = add(this.integral, scale(e, this.ki * dt));
      w = add(add(gyro, scale(e, this.kp)), this.integral);
    }
    const dq = [1, 0.5 * w[0] * dt, 0.5 * w[1] * dt, 0.5 * w[2] * dt];
    this.q = quatNormalize(quatMul(this.q, dq));
    this.updates++;
  }

  /** Rotation from the sensor frame to NED, or null before the first sample. */
  matrix() {
    return this.q === null ? null : matFromQuat(this.q);
  }
}

// ---- finding the mounting from a few still poses -------------------------------

/**
 * The rotation P (sensor -> body FRD) that makes the board's mounting true, from
 * poses the person holds still. Every vector is a SPECIFIC FORCE in the sensor
 * frame, averaged over a still second.
 *
 *   level   the board flat, the way it will be mounted
 *   nose    the end that will point forward lifted: the up vector gains a
 *           component along body +x, and that component names the forward axis
 *   right   (optional) the right-hand edge lowered: the up vector gains a
 *           component along body -y, which checks the person's idea of "right"
 */
export function solveMounting({ level, nose, right = null, minTiltDeg = 10 }) {
  const up = unit(level);
  if (norm(level) < 0.5) return { error: 'the level pose has no gravity in it' };
  const lift = angleBetweenDeg(up, unit(nose));
  if (lift < minTiltDeg) {
    return { error: `the nose pose is only ${lift.toFixed(1)}° from level; tilt it at least ${minTiltDeg}°` };
  }
  const n = unit(nose);
  const forward = unit(sub(n, scale(up, dot(n, up))));
  const down = neg(up);
  const rightAxis = cross(down, forward); // z x x = y for a right-handed frame
  const P = [forward, rightAxis, down];
  const out = {
    P,
    angles: anglesFromMatrix(P),
    noseTiltDeg: lift,
    rightTiltDeg: null,
    rightAgrees: null,
  };
  if (right !== null && norm(right) > 0.5) {
    const r = unit(right);
    const tilt = angleBetweenDeg(up, r);
    out.rightTiltDeg = tilt;
    if (tilt >= minTiltDeg) {
      const lateral = sub(r, scale(up, dot(r, up)));
      // Lowering the right edge tips the up vector toward the LEFT: -y_body.
      out.rightAgrees = dot(lateral, rightAxis) < 0;
    }
  }
  return out;
}

// ---- what each stage of the firmware should show, given a mounting ----------------

/** What the firmware's `accel` field should read for a chip that measured
 *  `specificForce`, under the contract: the gravity direction in body FRD. */
export const expectedFirmwareAccel = (P, specificForce) => neg(matVec(P, specificForce));

/** What the firmware's `gyro` field should read: the body rates. */
export const expectedFirmwareGyro = (P, gyro) => matVec(P, gyro);

/** Undo the firmware's alignment to get back what the chip itself measured. */
export const sensorFromAligned = (alignDeg, aligned) =>
  matVec(transpose(alignMatrix(alignDeg[0], alignDeg[1], alignDeg[2])), aligned);

// ---- the page's attitude readings ----------------------------------------------------

/** The firmware's own roll/pitch/yaw, drawn as the firmware believes the SENSOR
 *  to sit: body-to-NED from its angles, times the alignment it applies. If the
 *  firmware were right this matches the filter's matrix. */
export function firmwareBeliefSensorToNed(fw, alignDeg) {
  const R_body = bodyToNed(fw.roll, fw.pitch, fw.yaw);
  const R_align = alignMatrix(alignDeg[0], alignDeg[1], alignDeg[2]);
  return matMul(R_body, R_align);
}

/** The rotation the configurator gives its aircraft mesh for these angles:
 *  Euler(pitch, -yaw, -roll, 'YXZ') in three.js, written out as a matrix. */
export function configuratorMeshMatrix(rollDeg, pitchDeg, yawDeg) {
  return matMul(
    rotY(-yawDeg * D2R),
    matMul(rotX(pitchDeg * D2R), rotZ(-rollDeg * D2R)),
  );
}

/** The same attitude as the contract defines it, for a mesh whose local axes are
 *  the body axes seen through NED_TO_SCENE (nose -z, right wing +x, up +y). */
export function contractMeshMatrix(rollDeg, pitchDeg, yawDeg) {
  const R = bodyToNed(rollDeg, pitchDeg, yawDeg);
  return matMul(NED_TO_SCENE, matMul(R, transpose(NED_TO_SCENE)));
}

/** Signed difference of two angles in degrees, in (-180, 180]. */
export function angleDiffDeg(a, b) {
  let d = (a - b) % 360;
  if (d > 180) d -= 360;
  if (d <= -180) d += 360;
  return d;
}
