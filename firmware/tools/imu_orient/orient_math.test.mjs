// node --test firmware/tools/imu_orient/orient_math.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import * as M from './orient_math.js';

const near = (a, b, eps = 1e-9, msg = '') =>
  assert.ok(Math.abs(a - b) <= eps, `${msg} ${a} vs ${b}`);
const nearVec = (a, b, eps = 1e-9, msg = '') =>
  a.forEach((v, i) => near(v, b[i], eps, `${msg}[${i}]`));
const nearMat = (a, b, eps = 1e-9, msg = '') =>
  a.forEach((row, i) => nearVec(row, b[i], eps, `${msg} row ${i}`));

// All 24 proper rotations that take the axes to axes: every way a chip can be
// mounted square on a board.
function cubeRotations() {
  const out = [];
  const perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
  for (const p of perms) {
    for (let s = 0; s < 8; s++) {
      const m = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
      for (let r = 0; r < 3; r++) m[r][p[r]] = s & (1 << r) ? -1 : 1;
      if (Math.abs(M.det3(m) - 1) < 1e-9) out.push(m);
    }
  }
  return out;
}

test('there are 24 square mountings', () => assert.equal(cubeRotations().length, 24));

test('alignMatrix is ak_align.c: known matrices', () => {
  nearMat(M.alignMatrix(0, 0, 0), M.IDENTITY);
  nearMat(M.alignMatrix(180, 0, 0), [[1, 0, 0], [0, -1, 0], [0, 0, -1]], 1e-12);
  nearMat(M.alignMatrix(0, 0, 90), [[0, -1, 0], [1, 0, 0], [0, 0, 1]], 1e-12);
  nearMat(M.alignMatrix(0, 90, 0), [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], 1e-12);
});

test('anglesFromMatrix inverts alignMatrix', () => {
  for (const [r, p, y] of [[10, 20, 30], [-170, 45, 120], [90, -30, -60], [0, 0, 179]]) {
    const a = M.anglesFromMatrix(M.alignMatrix(r, p, y));
    nearMat(M.alignMatrix(a.roll, a.pitch, a.yaw), M.alignMatrix(r, p, y), 1e-9);
  }
});

test('anglesFromMatrix recovers every square mounting', () => {
  for (const R of cubeRotations()) {
    const a = M.anglesFromMatrix(R);
    nearMat(M.alignMatrix(a.roll, a.pitch, a.yaw), R, 1e-9);
  }
});

// A still board whose body (FRD) is tilted nose-up by theta and right-wing-down
// by phi, as the specific force a chip mounted with rotation P would measure.
function stillSpecificForce(P, rollDeg, pitchDeg) {
  const R_nb = M.bodyToNed(rollDeg, pitchDeg, 0);
  const up_body = M.neg([R_nb[2][0], R_nb[2][1], R_nb[2][2]]); // -(third row) = up in body
  return M.matVec(M.transpose(P), up_body); // body -> sensor
}

test('a level, correctly mounted body reads +1 on the sensor axis that points up', () => {
  const P = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]; // chip: x forward, y left, z up
  nearVec(stillSpecificForce(P, 0, 0), [0, 0, 1]);
});

test('solveMounting recovers all 24 mountings from three still poses', () => {
  for (const P of cubeRotations()) {
    const solved = M.solveMounting({
      level: stillSpecificForce(P, 0, 0),
      nose: stillSpecificForce(P, 0, 35),
      right: stillSpecificForce(P, 30, 0),
    });
    assert.equal(solved.error, undefined);
    nearMat(solved.P, P, 1e-9, 'P');
    assert.equal(solved.rightAgrees, true);
    near(solved.noseTiltDeg, 35, 1e-6);
  }
});

test('solveMounting notices a wrong idea of "right"', () => {
  const P = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
  const solved = M.solveMounting({
    level: stillSpecificForce(P, 0, 0),
    nose: stillSpecificForce(P, 0, 35),
    right: stillSpecificForce(P, -30, 0), // the LEFT edge was lowered
  });
  assert.equal(solved.rightAgrees, false);
});

test('solveMounting refuses a pose that is not tilted enough', () => {
  const P = M.IDENTITY;
  const solved = M.solveMounting({
    level: stillSpecificForce(P, 0, 0),
    nose: stillSpecificForce(P, 0, 4),
  });
  assert.match(solved.error, /tilt it at least/);
});

test('sensorFromAligned undoes the firmware alignment', () => {
  const sensor = [0.12, -0.7, 0.69];
  const aligned = M.matVec(M.alignMatrix(180, 0, 90), sensor);
  nearVec(M.sensorFromAligned([180, 0, 90], aligned), sensor);
});

// ---- the independent filter ----------------------------------------------------

function simulate(P, seconds, rates) {
  // Truth is a body-to-NED rotation integrated from body rates; the chip sees
  // the rates and the specific force through the mounting P.
  const dt = 0.005;
  let q = [1, 0, 0, 0];
  const filter = new M.PhysicalFilter({ kp: 4, ki: 0.05 });
  for (let t = 0; t < seconds; t += dt) {
    const w = rates(t); // body rates, rad/s, FRD
    q = M.quatNormalize(M.quatMul(q, [1, 0.5 * w[0] * dt, 0.5 * w[1] * dt, 0.5 * w[2] * dt]));
    const R_nb = M.matFromQuat(q);
    const up_body = M.neg([R_nb[2][0], R_nb[2][1], R_nb[2][2]]);
    filter.update(M.matVec(M.transpose(P), w), M.matVec(M.transpose(P), up_body), dt);
  }
  return { truth: M.matFromQuat(q), R_ns: filter.matrix() };
}

test('the filter follows a rotating board through any mounting', () => {
  for (const P of cubeRotations().filter((_, i) => i % 5 === 0)) {
    const { truth, R_ns } = simulate(P, 12, (t) => [
      0.8 * Math.sin(0.9 * t),
      0.6 * Math.cos(0.7 * t),
      0.4 * Math.sin(0.5 * t + 1),
    ]);
    const R_nb = M.matMul(R_ns, M.transpose(P)); // sensor->NED times sensor->body inverse
    const got = M.anglesFromBodyToNed(R_nb);
    const want = M.anglesFromBodyToNed(truth);
    near(M.angleDiffDeg(got.roll, want.roll), 0, 2.0, 'roll');
    near(M.angleDiffDeg(got.pitch, want.pitch), 0, 2.0, 'pitch');
  }
});

test('a level board settles at roll 0, pitch 0 for any mounting', () => {
  for (const P of cubeRotations()) {
    const { R_ns } = simulate(P, 1, () => [0, 0, 0]);
    const a = M.anglesFromBodyToNed(M.matMul(R_ns, M.transpose(P)));
    near(a.roll, 0, 1e-6);
    near(a.pitch, 0, 1e-6);
  }
});

// ---- the mapping the configurator draws -------------------------------------------

test('the configurator mesh matrix is the contract, for any attitude', () => {
  for (const [r, p, y] of [[0, 0, 0], [30, 0, 0], [0, 30, 0], [0, 0, 90], [25, -40, 130], [-170, 80, -45]]) {
    nearMat(M.configuratorMeshMatrix(r, p, y), M.contractMeshMatrix(r, p, y), 1e-9, `${r},${p},${y}`);
  }
});

test('pitch +30 raises the nose, roll +30 lowers the right wing, yaw +90 turns right (scene axes)', () => {
  // The aircraft mesh: nose -z, right wing +x, up +y.
  const nose = [0, 0, -1];
  const rightWing = [1, 0, 0];
  const up = (v) => v[1];
  assert.ok(up(M.matVec(M.configuratorMeshMatrix(0, 30, 0), nose)) > 0.4, 'nose up');
  assert.ok(up(M.matVec(M.configuratorMeshMatrix(30, 0, 0), rightWing)) < -0.4, 'right wing down');
  const turned = M.matVec(M.configuratorMeshMatrix(0, 0, 90), nose);
  near(turned[0], 1, 1e-9, 'yaw +90 points the nose to the right of the viewer, at the start heading');
});

// ---- what a driver that did not flip the accelerometer would do ----------------------

// The firmware's accel-only formulas (ak_estimator.c): its `accel` field is read
// as the DOWN direction in the body.
const fwAttitudeFromAccel = (a) => ({
  roll: Math.atan2(a[1], a[2]) * M.R2D,
  pitch: Math.atan2(-a[0], Math.hypot(a[1], a[2])) * M.R2D,
});

test('identity alignment on a chip with x forward, y left, z up: roll right, pitch MIRRORED', () => {
  const P = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]; // the true mounting
  const f = stillSpecificForce(P, 0, 25); // body pitched nose UP 25 deg
  const a = fwAttitudeFromAccel(f); // identity alignment: accel = specific force as measured
  near(a.pitch, -25, 1e-6, 'nose up reads negative pitch');
  const g = stillSpecificForce(P, 25, 0); // right wing down 25 deg
  near(fwAttitudeFromAccel(g).roll, 25, 1e-6, 'roll sign is right by coincidence');
});

test('the alignment that is right for the gyro makes the accelerometer read upside down', () => {
  const P = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
  const angles = M.anglesFromMatrix(P); // roll 180
  const R = M.alignMatrix(angles.roll, angles.pitch, angles.yaw);
  const f = stillSpecificForce(P, 0, 0); // level
  const aligned = M.matVec(R, f); // what ak_align_apply hands the estimator
  const a = fwAttitudeFromAccel(aligned);
  near(Math.abs(a.roll), 180, 1e-6, 'the estimator is told the board is inverted');
  // ...and the gyro, aligned by the same matrix, is right:
  nearVec(M.matVec(R, M.matVec(M.transpose(P), [0.1, 0.2, 0.3])), [0.1, 0.2, 0.3]);
});

test('with the accelerometer negated the same alignment is right for every mounting', () => {
  for (const P of cubeRotations()) {
    const a = M.anglesFromMatrix(P);
    const R = M.alignMatrix(a.roll, a.pitch, a.yaw);
    for (const [roll, pitch] of [[0, 0], [0, 30], [25, 0], [-20, -35]]) {
      const f = stillSpecificForce(P, roll, pitch);
      const got = fwAttitudeFromAccel(M.neg(M.matVec(R, f)));
      near(M.angleDiffDeg(got.roll, roll), 0, 1e-6, 'roll');
      near(M.angleDiffDeg(got.pitch, pitch), 0, 1e-6, 'pitch');
    }
  }
});

test('expectedFirmwareAccel is the gravity direction in body FRD', () => {
  const P = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
  nearVec(M.expectedFirmwareAccel(P, stillSpecificForce(P, 0, 0)), [0, 0, 1]);
});

test('the firmware belief matches the physical filter when the firmware is right', () => {
  const P = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
  const a = M.anglesFromMatrix(P);
  const truthBody = M.bodyToNed(15, -10, 40);
  const R_ns = M.matMul(truthBody, P); // sensor -> NED
  const belief = M.firmwareBeliefSensorToNed(M.anglesFromBodyToNed(truthBody), [a.roll, a.pitch, a.yaw]);
  nearMat(belief, R_ns, 1e-9);
});
