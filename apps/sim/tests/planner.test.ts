import { describe, expect, it } from 'vitest';
import { AK_Q5_MK1 } from '../src/airframes/specs';
import { createInitialGainsMap } from '../src/controllers/registry';
import { DEFAULT_REALISM } from '../src/physics/types';
import { planSegmentAStar } from '../src/planner/astar';
import { runControllerBenchmark } from '../src/planner/benchmark';
import { MinSnapTrajectory } from '../src/planner/minSnap';
import { defaultMissionForVehicle } from '../src/planner/presets';
import { obstacleSdf, type Obstacle } from '../src/planner/types';
import { STATIC_WORLD_OBSTACLES, terrainHeightAt } from '../src/render/terrain';
import { GhostRecorder } from '../src/state/ghost';
import { decodeShareHash, encodeShareHash } from '../src/state/shareUrl';

describe('3D Terrain & Obstacle-Aware A* Planner', () => {
  it('routes cleanly around a blocking cylinder pylon', () => {
    const obs: Obstacle[] = [
      { id: 'p1', kind: 'cylinder', centerXy: [0, 0], radius: 2.0, zMin: 0, zMax: 12 },
    ];
    const path = planSegmentAStar([-12, 0, 5], [12, 0, 5], obs, 1.2, 0.9);
    expect(path.length).toBeGreaterThan(2);
    for (let i = 1; i < path.length - 1; i++) {
      const p = path[i]!;
      expect(obstacleSdf(p[0], p[1], p[2], obs[0]!)).toBeGreaterThan(0.5);
    }
  });

  it('routes cleanly around static open-world box hangars and respects mountain terrain clearance', () => {
    const start: [number, number, number] = [-16, -22, 6];
    const goal: [number, number, number] = [-54, -22, 6]; // Directly behind Main Hangar at [-34, -22]
    const path = planSegmentAStar(
      start,
      goal,
      STATIC_WORLD_OBSTACLES,
      1.6,
      undefined,
      (x, y) => terrainHeightAt('open_world', x, y),
      2.5,
    );
    expect(path.length).toBeGreaterThan(2);
    const hangar = STATIC_WORLD_OBSTACLES[0]!;
    for (let i = 1; i < path.length - 1; i++) {
      const p = path[i]!;
      expect(obstacleSdf(p[0], p[1], p[2], hangar)).toBeGreaterThan(0.4);
      expect(p[2]).toBeGreaterThanOrEqual(terrainHeightAt('open_world', p[0], p[1]) + 2.0);
    }
  });
});

describe('MinSnapTrajectory', () => {
  it('interpolates every waypoint exactly and respects closed-loop periodicity', () => {
    const wps: [number, number, number][] = [
      [0, -10, 5],
      [12, 0, 6],
      [0, 10, 5.5],
      [-12, 0, 5],
    ];
    const traj = MinSnapTrajectory.build(wps, { vMax: 9, aMax: 10 }, true);

    for (let i = 0; i < wps.length; i++) {
      const t = traj.cumTimes[i]!;
      const ref = traj.flatReference(t, true);
      expect(ref.position[0]).toBeCloseTo(wps[i]![0], 3);
      expect(ref.position[1]).toBeCloseTo(wps[i]![1], 3);
      expect(ref.position[2]).toBeCloseTo(wps[i]![2], 3);
    }

    const r0 = traj.flatReference(0, true);
    const rEnd = traj.flatReference(traj.totalTime, true);
    expect(rEnd.velocity[0]).toBeCloseTo(r0.velocity[0], 3);
    expect(rEnd.velocity[1]).toBeCloseTo(r0.velocity[1], 3);
    expect(rEnd.acceleration[0]).toBeCloseTo(r0.acceleration[0], 2);
  });

  it('matches live initial velocity and enters smooth end-loiter for fixed-wing click-to-fly goals', () => {
    const traj = MinSnapTrajectory.build(
      [
        [0, 0, 20],
        [45, 25, 24],
      ],
      { vMax: 16, aMax: 10 },
      false,
      { startVel: [12, 4, 0], endLoiterRadiusM: 25, endLoiterSpeedMps: 16 },
    );
    const r0 = traj.flatReference(0, true);
    expect(r0.velocity[0]).toBeCloseTo(12, 2);
    expect(r0.velocity[1]).toBeCloseTo(4, 2);

    const rLoiter = traj.flatReference(traj.totalTime + 2.0, true);
    const dEnd = Math.hypot(rLoiter.position[0] - 45, rLoiter.position[1] - 25);
    expect(dEnd).toBeCloseTo(25, 2);
  });
});

describe('Controller Benchmark Runner', () => {
  it('evaluates all 4 multirotor autonomous controllers on a mission', () => {
    const traj = MinSnapTrajectory.build(
      [
        [0, 0, 5],
        [10, 0, 5.5],
        [10, 8, 5],
        [0, 8, 5.5],
      ],
      { vMax: 8, aMax: 9 },
      true,
    );
    const rows = runControllerBenchmark(
      AK_Q5_MK1,
      traj,
      [],
      createInitialGainsMap(),
      DEFAULT_REALISM,
      () => 0,
    );
    expect(rows).toHaveLength(4);
    for (const r of rows) {
      expect(r.crashed).toBe(false);
      expect(r.rmsErrorM).toBeLessThan(2.5);
    }
  });
});

describe('Share URL & Ghost Recorder', () => {
  it('round-trips mission, vehicle, controller, and gains through URL hash', () => {
    const mission = defaultMissionForVehicle('ak_q5_mk1');
    const hash = encodeShareHash('ak_q5_mk1', 'quad_nmpc', { q_pos: 42, r_yaw_rate: 0.15 }, mission);
    const decoded = decodeShareHash(hash);
    expect(decoded).not.toBeNull();
    expect(decoded!.vehicle).toBe('ak_q5_mk1');
    expect(decoded!.controller).toBe('quad_nmpc');
    expect(decoded!.gains.q_pos).toBe(42);
    expect(decoded!.waypoints.length).toBe(mission.waypoints.length);
  });

  it('interpolates saved ghost poses smoothly across time', () => {
    const rec = new GhostRecorder();
    rec.startNewRun();
    for (let i = 0; i <= 20; i++) {
      rec.record(i * 0.1, [i, 0, 5], [1, 0, 0, 0]);
    }
    const ghost = rec.commitAsGhost('NMPC');
    expect(ghost).not.toBeNull();
    const mid = rec.sampleGhostAt(0.55, false);
    expect(mid).not.toBeNull();
    expect(mid!.position[0]).toBeCloseTo(5.5, 1);
  });
});
