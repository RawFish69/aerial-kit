import { describe, expect, it } from 'vitest';
import { AK_Q5_MK1, AK_W1_MK1, AK_W2_MK1 } from '../src/airframes/specs';
import { bodyQuatToThreeMat3, hudAngles, levelFluQuat, levelFrdQuat } from '../src/math/vec3';
import { FixedWingPlant, liftCoefficient } from '../src/physics/fixedWing';
import { MultirotorPlant } from '../src/physics/multirotor';
import { DEFAULT_REALISM } from '../src/physics/types';

const G = 9.81;

describe('Coordinate transforms', () => {
  it('maps level FLU and FRD quaternions into right-handed Three.js frames', () => {
    for (const heading of [0, Math.PI / 2, Math.PI, -Math.PI / 3]) {
      const mFlu = bodyQuatToThreeMat3(levelFluQuat(heading), 'flu');
      const detFlu =
        mFlu[0] * (mFlu[4] * mFlu[8] - mFlu[5] * mFlu[7]) -
        mFlu[1] * (mFlu[3] * mFlu[8] - mFlu[5] * mFlu[6]) +
        mFlu[2] * (mFlu[3] * mFlu[7] - mFlu[4] * mFlu[6]);
      expect(detFlu).toBeCloseTo(1.0, 6);

      const mFrd = bodyQuatToThreeMat3(levelFrdQuat(heading), 'frd');
      const detFrd =
        mFrd[0] * (mFrd[4] * mFrd[8] - mFrd[5] * mFrd[7]) -
        mFrd[1] * (mFrd[3] * mFrd[8] - mFrd[5] * mFrd[6]) +
        mFrd[2] * (mFrd[3] * mFrd[7] - mFrd[4] * mFrd[6]);
      expect(detFrd).toBeCloseTo(1.0, 6);

      // Local +Y up maps to world +Y up when level
      expect(mFlu[4]).toBeCloseTo(1.0, 6);
      expect(mFrd[4]).toBeCloseTo(1.0, 6);

      const angFlu = hudAngles(levelFluQuat(heading), 'flu');
      expect(angFlu.roll).toBeCloseTo(0, 5);
      expect(angFlu.pitch).toBeCloseTo(0, 5);

      const angFrd = hudAngles(levelFrdQuat(heading), 'frd');
      expect(angFrd.roll).toBeCloseTo(0, 5);
      expect(angFrd.pitch).toBeCloseTo(0, 5);
    }
  });
});

describe('MultirotorPlant (AK Q5 Mk1)', () => {
  it('holds altitude at hover collective thrust without drifting', () => {
    const plant = new MultirotorPlant(AK_Q5_MK1);
    plant.reset([0, 0, 5.0], 0);
    const hoverWrench = { forceBody: [0, 0, AK_Q5_MK1.massKg * G] as [number, number, number], momentBody: [0, 0, 0] as [number, number, number] };

    for (let i = 0; i < 400; i++) {
      plant.step(hoverWrench, 0.0025, DEFAULT_REALISM);
    }
    const s = plant.getState();
    expect(s.position[2]).toBeGreaterThan(4.85);
    expect(s.position[2]).toBeLessThan(5.15);
    expect(Math.hypot(s.position[0], s.position[1])).toBeLessThan(0.05);
    expect(plant.getPhysicsVectors().rotorThrusts).toHaveLength(4);
  });

  it('produces asymmetric roll when single-motor power-loss fault is injected', () => {
    const plant = new MultirotorPlant(AK_Q5_MK1);
    plant.reset([0, 0, 6.0], 0);
    const hoverWrench = { forceBody: [0, 0, AK_Q5_MK1.massKg * G] as [number, number, number], momentBody: [0, 0, 0] as [number, number, number] };
    const faultRealism = { ...DEFAULT_REALISM, failedMotorIndex: 1 };

    for (let i = 0; i < 120; i++) {
      plant.step(hoverWrench, 0.0025, faultRealism);
    }
    const s = plant.getState();
    expect(Math.abs(s.omega[0])).toBeGreaterThan(1.0);
  });

  it('returns delayed state from IMU history when imuDelayMs > 0', () => {
    const plant = new MultirotorPlant(AK_Q5_MK1);
    plant.reset([0, 0, 5.0], 0);
    const highWrench = { forceBody: [0, 0, AK_Q5_MK1.massKg * G * 1.8] as [number, number, number], momentBody: [0, 0, 0] as [number, number, number] };
    for (let i = 0; i < 40; i++) {
      plant.step(highWrench, 0.0025, DEFAULT_REALISM);
    }
    const live = plant.getState();
    const delayed = plant.getSensedState(25);
    expect(delayed.t).toBeLessThan(live.t - 0.015);
    expect(delayed.position[2]).toBeLessThan(live.position[2]);
  });
});

describe('FixedWingPlant (AK W2 Mk1 & AK W1 Mk1)', () => {
  it('blends lift coefficient smoothly past stall angle (Beard & McLain)', () => {
    const clSmall = liftCoefficient(0.08, 0.06, 3.6, (14 * Math.PI) / 180, 25);
    const clPreStall = liftCoefficient((12 * Math.PI) / 180, 0.06, 3.6, (14 * Math.PI) / 180, 25);
    const clPostStall = liftCoefficient((32 * Math.PI) / 180, 0.06, 3.6, (14 * Math.PI) / 180, 25);
    expect(clPreStall).toBeGreaterThan(clSmall);
    expect(clPostStall).toBeLessThan(clPreStall * 1.2);
  });

  it('flies forward stably at cruise speed for both twin and single wings and exposes aero vectors', () => {
    for (const spec of [AK_W2_MK1, AK_W1_MK1]) {
      const plant = new FixedWingPlant(spec);
      plant.reset([0, 0, 35], 0);
      const trimWrench = {
        forceBody: [spec.envelope.trimThrottleN, 0, 0] as [number, number, number],
        momentBody: [0, 0, 0] as [number, number, number],
      };
      for (let i = 0; i < 400; i++) {
        plant.step(trimWrench, 0.0025, DEFAULT_REALISM);
      }
      const s = plant.getState();
      expect(s.position[0]).toBeGreaterThan(10);
      expect(s.airspeed).toBeGreaterThan(8);
      expect(s.crashed).toBe(false);
      const vecs = plant.getPhysicsVectors();
      expect(vecs.liftEnu).toBeDefined();
      expect(vecs.dragEnu).toBeDefined();
      expect(vecs.thrustEnu).toBeDefined();
    }
  });

  it('respects pitch-first priority saturation in elevon allocation', () => {
    const plant = new FixedWingPlant(AK_W2_MK1);
    const maxE = AK_W2_MK1.elevons.maxDeflectionRad;
    const alloc = plant.allocateWrench({
      forceBody: [1.0, 0, 0],
      momentBody: [0.5, maxE, 0],
    });
    // When pitch consumes full travel, both elevons saturate equally at +maxE
    expect(alloc.elevonCmdRad[0]).toBeCloseTo(maxE, 6);
    expect(alloc.elevonCmdRad[1]).toBeCloseTo(maxE, 6);
  });
});
