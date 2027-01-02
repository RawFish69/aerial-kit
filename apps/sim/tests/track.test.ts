import { describe, expect, it } from 'vitest';
import { AK_Q5_MK1, AK_W2_MK1 } from '../src/airframes/specs';
import { createControllerInstance } from '../src/controllers/registry';
import { defaultGainsFor, type ControllerId } from '../src/controllers/types';
import { v3Norm, v3Sub, type Vec3 } from '../src/math/vec3';
import { MultirotorPlant } from '../src/physics/multirotor';
import { DEFAULT_REALISM } from '../src/physics/types';
import { routeWaypointsAStar } from '../src/planner/astar';
import { MinSnapTrajectory } from '../src/planner/minSnap';
import { defaultMissionForVehicle, PRESET_MISSIONS } from '../src/planner/presets';
import { obstacleSdf, type GateSpec } from '../src/planner/types';
import { STATIC_WORLD_OBSTACLES, terrainHeightAt, WATER_LEVEL_M } from '../src/render/terrain';

const terrainFn = (x: number, y: number) => terrainHeightAt('open_world', x, y);

/** Gate basis matching Three.js rotation.order = 'YXZ': Ry(yaw - pi/2) * Rx(pitch) * Rz(roll). */
function gateBasis(g: GateSpec): { fwd: Vec3; right: Vec3; up: Vec3 } {
  const ry = g.yawRad - Math.PI / 2;
  const rx = g.pitchRad ?? 0;
  const rz = g.rollRad ?? 0;
  const cy = Math.cos(ry), sy = Math.sin(ry);
  const cx = Math.cos(rx), sx = Math.sin(rx);
  const cz = Math.cos(rz), sz = Math.sin(rz);

  const apply = (lx: number, ly: number, lz: number): Vec3 => {
    const x1 = cz * lx - sz * ly;
    const y1 = sz * lx + cz * ly;
    const z1 = lz;
    const x2 = x1;
    const y2 = cx * y1 - sx * z1;
    const z2 = sx * y1 + cx * z1;
    const x3 = cy * x2 + sy * z2;
    const y3 = y2;
    const z3 = -sy * x2 + cy * z2;
    return [x3, -z3, y3];
  };
  return {
    right: apply(1, 0, 0),
    up: apply(0, 1, 0),
    fwd: apply(0, 0, -1),
  };
}

function gateLegBottoms(g: GateSpec): [Vec3, Vec3] {
  const { right, up } = gateBasis(g);
  const outerThick = 0.28;
  const dx = g.widthM / 2 + outerThick * 0.5;
  const dy = -g.heightM / 2 - outerThick;
  const corner = (sx: number): Vec3 => [
    g.center[0] + right[0] * sx * dx + up[0] * dy,
    g.center[1] + right[1] * sx * dx + up[1] * dy,
    g.center[2] + right[2] * sx * dx + up[2] * dy,
  ];
  return [corner(-1), corner(1)];
}

describe('Airfield & Canyon 12-Gate Circuit', () => {
  const mission = defaultMissionForVehicle('ak_q5_mk1');
  const allObs = [...STATIC_WORLD_OBSTACLES, ...mission.obstacles];
  const routed = routeWaypointsAStar(
    mission.waypoints.map((w) => w.position),
    allObs,
    mission.closedLoop,
    mission.useAStar,
    1.7,
    terrainFn,
    2.8,
  );
  const traj = MinSnapTrajectory.build(routed, { vMax: mission.vMax, aMax: mission.aMax }, mission.closedLoop);
  const gatesWithBasis = mission.gates.map((g) => ({
    spec: g,
    ...gateBasis(g),
    legs: gateLegBottoms(g),
  }));

  it('has 12 oriented 3D gates, 6 slalom pylons, dramatic elevation swing, and clean figure-8 crossover', () => {
    expect(mission.id).toBe('airfield_race');
    expect(mission.gates).toHaveLength(12);
    expect(mission.obstacles).toHaveLength(6);
    expect(routed).toHaveLength(mission.waypoints.length + 1); // Zero A* detours

    const agls = mission.gates.map(
      (g) => g.center[2] - Math.max(terrainFn(g.center[0], g.center[1]), WATER_LEVEL_M),
    );
    expect(Math.min(...agls)).toBeLessThan(3.5);
    expect(Math.max(...agls)).toBeGreaterThan(15.0);

    const rolls = mission.gates.map((g) => g.rollRad ?? 0);
    expect(Math.min(...rolls)).toBeLessThan(-0.35);
    expect(Math.max(...rolls)).toBeGreaterThan(0.35);
    const pitches = mission.gates.map((g) => g.pitchRad ?? 0);
    expect(Math.min(...pitches)).toBeLessThan(-0.25); // Plunging dive gate
    expect(Math.max(...pitches)).toBeGreaterThan(0.3);   // Steep climb gate

    // Verify true 3D figure-8 crossover with large vertical separation
    const samples = Array.from({ length: 400 }, (_, i) =>
      traj.flatReference((i / 400) * traj.totalTime, true).position,
    );
    let maxCrossSep = 0;
    for (let i = 0; i < samples.length; i++) {
      for (let j = i + 25; j < samples.length - 25; j++) {
        const xy = Math.hypot(samples[i]![0] - samples[j]![0], samples[i]![1] - samples[j]![1]);
        if (xy < 1.0) {
          maxCrossSep = Math.max(maxCrossSep, Math.abs(samples[i]![2] - samples[j]![2]));
        }
      }
    }
    expect(maxCrossSep).toBeGreaterThan(9.0);
  });

  const controllerCases: { id: ControllerId; maxRms: number; maxErr: number; maxGateOff: number }[] = [
    { id: 'quad_nmpc', maxRms: 0.75, maxErr: 1.35, maxGateOff: 0.6 },
    { id: 'quad_geometric', maxRms: 0.65, maxErr: 1.15, maxGateOff: 0.5 },
    { id: 'quad_cascade', maxRms: 1.0, maxErr: 1.75, maxGateOff: 0.7 },
    { id: 'quad_mppi', maxRms: 1.2, maxErr: 2.1, maxGateOff: 1.35 },
  ];

  for (const tc of controllerCases) {
    it(`completes a full lap with AK Q5 Mk1 under ${tc.id} with zero impacts`, () => {
      const dt = 0.0025; // Matches App.tsx 400 Hz physics loop
      const tOffset = 0.45;
      const steps = Math.round((traj.totalTime * 1.1) / dt);
      const startRef = traj.flatReference(tOffset, true);

      const ctrl = createControllerInstance(tc.id);
      const gains = defaultGainsFor(ctrl);
      const plant = new MultirotorPlant(AK_Q5_MK1);
      plant.reset(startRef.position, startRef.yaw ?? 0, startRef.velocity, 0x42424242);

      let sumErrSq = 0;
      let maxErr = 0;
      let minAgl = Infinity;
      let minObsSdf = Infinity;
      let minLegDist = Infinity;
      const passedOrder: number[] = [];
      let nextExpectedIdx = 1; // Spawns at t=0.45s just past gate-1, mirroring App.tsx

      const prevAlong = gatesWithBasis.map((g) => {
        const d = v3Sub(startRef.position, g.spec.center);
        return d[0] * g.fwd[0] + d[1] * g.fwd[1] + d[2] * g.fwd[2];
      });

      for (let i = 0; i < steps; i++) {
        const sensed = plant.getState();
        const ref = traj.flatReference(sensed.t + tOffset, true);
        const out = ctrl.step({
          state: sensed,
          spec: AK_Q5_MK1,
          dt,
          gains,
          sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
          ref,
          evalRefAt: (tF) => traj.flatReference(tF + tOffset, true),
          obstacles: allObs,
        });
        const next = plant.step(out.wrench, dt, DEFAULT_REALISM, terrainFn);
        expect(next.crashed).toBe(false);

        const err = v3Norm(v3Sub(next.position, ref.position));
        sumErrSq += err * err;
        if (err > maxErr) maxErr = err;

        const groundOrWater = Math.max(terrainFn(next.position[0], next.position[1]), WATER_LEVEL_M);
        minAgl = Math.min(minAgl, next.position[2] - groundOrWater);

        if (i % 4 === 0) {
          for (const obs of allObs) {
            minObsSdf = Math.min(minObsSdf, obstacleSdf(next.position[0], next.position[1], next.position[2], obs));
          }
        }

        for (let gi = 0; gi < gatesWithBasis.length; gi++) {
          const g = gatesWithBasis[gi]!;
          const d = v3Sub(next.position, g.spec.center);
          const along = d[0] * g.fwd[0] + d[1] * g.fwd[1] + d[2] * g.fwd[2];
          if (prevAlong[gi]! < 0 && along >= 0 && Math.abs(along) < 1.5) {
            const lr = d[0] * g.right[0] + d[1] * g.right[1] + d[2] * g.right[2];
            const lu = d[0] * g.up[0] + d[1] * g.up[1] + d[2] * g.up[2];
            if (Math.hypot(lr, lu) < 5.0) {
              // Must clear all 4 gate frame bars with generous physical quad radius margin
              expect(Math.abs(lr)).toBeLessThan(g.spec.widthM / 2 - 0.25);
              expect(Math.abs(lu)).toBeLessThan(g.spec.heightM / 2 - 0.25);
              expect(Math.max(Math.abs(lr), Math.abs(lu))).toBeLessThan(tc.maxGateOff);
              if (gi === nextExpectedIdx) {
                passedOrder.push(gi + 1);
                nextExpectedIdx = (nextExpectedIdx + 1) % gatesWithBasis.length;
              }
            }
          }
          prevAlong[gi] = along;

          if (i % 8 === 0) {
            for (const leg of g.legs) {
              if (next.position[2] <= leg[2] + 0.25) {
                minLegDist = Math.min(minLegDist, Math.hypot(next.position[0] - leg[0], next.position[1] - leg[1]));
              }
            }
          }
        }
      }

      const rms = Math.sqrt(sumErrSq / steps);
      expect(passedOrder.length).toBeGreaterThanOrEqual(12);
      expect(passedOrder.slice(0, 12)).toEqual([2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 1]);
      expect(minAgl).toBeGreaterThan(1.5);
      expect(minObsSdf).toBeGreaterThan(1.0);
      expect(minLegDist).toBeGreaterThan(1.5);
      expect(rms).toBeLessThan(tc.maxRms);
      expect(maxErr).toBeLessThan(tc.maxErr);
    });
  }
});

describe('All Preset Missions', () => {
  it('compile cleanly with A* + MinSnap and stay above terrain', () => {
    for (const m of PRESET_MISSIONS) {
      const isWing = m.id === 'lake_fig8';
      const allObs = [...STATIC_WORLD_OBSTACLES, ...m.obstacles];
      const routed = routeWaypointsAStar(
        m.waypoints.map((w) => w.position),
        allObs,
        m.closedLoop,
        m.useAStar,
        isWing ? 4.5 : 1.7,
        terrainFn,
        isWing ? 10.0 : 2.8,
      );
      const traj = MinSnapTrajectory.build(routed, { vMax: m.vMax, aMax: m.aMax }, m.closedLoop);
      expect(traj.totalTime).toBeGreaterThan(5);
      const samples = traj.samplePolyline(120);
      for (const p of samples) {
        expect(Number.isFinite(p[0]) && Number.isFinite(p[1]) && Number.isFinite(p[2])).toBe(true);
        expect(p[2]).toBeGreaterThan(terrainFn(p[0], p[1]) + 1.0);
      }
    }
    expect(defaultMissionForVehicle(AK_W2_MK1.id).id).toBe('lake_fig8');
  });
});
