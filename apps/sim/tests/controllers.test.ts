import { describe, expect, it } from 'vitest';
import { AK_Q5_MK1, AK_W1_MK1, AK_W2_MK1 } from '../src/airframes/specs';
import { createControllerInstance } from '../src/controllers/registry';
import { defaultGainsFor, type ControllerId } from '../src/controllers/types';
import { v3Norm, v3Sub } from '../src/math/vec3';
import { FixedWingPlant } from '../src/physics/fixedWing';
import { MultirotorPlant } from '../src/physics/multirotor';
import { DEFAULT_REALISM } from '../src/physics/types';
import { MinSnapTrajectory } from '../src/planner/minSnap';

describe('Multirotor Controllers (Cascade, Geometric, NMPC, MPPI, Manual)', () => {
  const hoverTarget = {
    position: [4, 2, 5] as [number, number, number],
    velocity: [0, 0, 0] as [number, number, number],
    acceleration: [0, 0, 0] as [number, number, number],
    jerk: [0, 0, 0] as [number, number, number],
    yaw: 0,
    yawRate: 0,
  };

  for (const id of ['quad_cascade', 'quad_geometric', 'quad_nmpc', 'quad_mppi'] as ControllerId[]) {
    it(`${id} converges cleanly to a step target`, () => {
      const plant = new MultirotorPlant(AK_Q5_MK1);
      plant.reset([0, 0, 3], 0);
      const ctrl = createControllerInstance(id);
      const gains = defaultGainsFor(ctrl);
      const dt = 0.005;

      for (let i = 0; i < 800; i++) {
        const s = plant.getState();
        const out = ctrl.step({
          state: s,
          spec: AK_Q5_MK1,
          dt,
          gains,
          sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
          ref: hoverTarget,
          evalRefAt: () => hoverTarget,
          obstacles: [],
        });
        plant.step(out.wrench, dt, DEFAULT_REALISM);
      }

      const finalErr = v3Norm(v3Sub(plant.getState().position, hoverTarget.position));
      expect(finalErr).toBeLessThan(0.6);
      expect(plant.getState().crashed).toBe(false);
    });
  }

  it('Geometric SE(3) recovers from a 130-degree inverted roll upset', () => {
    const plant = new MultirotorPlant(AK_Q5_MK1);
    plant.reset([0, 0, 12], 0);
    plant.applyFlipDisturbance(130);

    const ctrl = createControllerInstance('quad_geometric');
    const gains = defaultGainsFor(ctrl);
    const ref = {
      position: [0, 0, 12] as [number, number, number],
      velocity: [0, 0, 0] as [number, number, number],
      acceleration: [0, 0, 0] as [number, number, number],
      jerk: [0, 0, 0] as [number, number, number],
      yaw: 0,
      yawRate: 0,
    };

    for (let i = 0; i < 800; i++) {
      const out = ctrl.step({
        state: plant.getState(),
        spec: AK_Q5_MK1,
        dt: 0.005,
        gains,
        sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
        ref,
      });
      plant.step(out.wrench, 0.005, DEFAULT_REALISM);
    }

    const s = plant.getState();
    expect(s.crashed).toBe(false);
    expect(v3Norm(v3Sub(s.position, ref.position))).toBeLessThan(1.2);
  });

  it('Manual Angle mode holds steady hover when sticks are centered', () => {
    const plant = new MultirotorPlant(AK_Q5_MK1);
    plant.reset([0, 0, 4], 0);
    const ctrl = createControllerInstance('quad_manual_angle');
    const gains = defaultGainsFor(ctrl);

    for (let i = 0; i < 400; i++) {
      const out = ctrl.step({
        state: plant.getState(),
        spec: AK_Q5_MK1,
        dt: 0.005,
        gains,
        sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
        ref: hoverTarget,
      });
      plant.step(out.wrench, 0.005, DEFAULT_REALISM);
    }
    expect(Math.abs(plant.getState().velocity[2])).toBeLessThan(0.35);
    expect(plant.getState().position[2]).toBeGreaterThan(3.5);
  });
});

describe('Fixed-Wing Controllers (L1 + TECS, Stabilize, Naive PID)', () => {
  it('L1 + TECS tracks a closed alpine circuit on AK W2 Mk1 and AK W1 Mk1 without crashing', () => {
    const traj = MinSnapTrajectory.build(
      [
        [0, 0, 35],
        [55, 35, 40],
        [85, 0, 35],
        [40, -35, 32],
      ],
      { vMax: 17, aMax: 10 },
      true,
    );

    for (const spec of [AK_W2_MK1, AK_W1_MK1]) {
      const plant = new FixedWingPlant(spec);
      const startRef = traj.flatReference(0, true);
      const yaw0 = startRef.yaw ?? 0;
      const v0 = spec.envelope.cruiseAirspeedMps;
      plant.reset(startRef.position, yaw0, [v0 * Math.cos(yaw0), v0 * Math.sin(yaw0), 0]);

      const ctrl = createControllerInstance('wing_l1_tecs');
      const gains = defaultGainsFor(ctrl);

      for (let i = 0; i < 1600; i++) {
        const s = plant.getState();
        const out = ctrl.step({
          state: s,
          spec,
          dt: 0.005,
          gains,
          sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
          ref: traj.flatReference(s.t, true),
          evalRefAt: (tF) => traj.flatReference(tF, true),
        });
        plant.step(out.wrench, 0.005, DEFAULT_REALISM);
      }

      const finalState = plant.getState();
      expect(finalState.crashed).toBe(false);
      expect(finalState.airspeed).toBeGreaterThan(spec.envelope.minAirspeedMps * 0.85);
      expect(finalState.position[2]).toBeGreaterThan(15);
    }
  });
});
