import { describe, expect, it } from 'vitest';
import { AK_Q5_MK1 } from '../src/airframes/specs';
import { createInitialGainsMap } from '../src/controllers/registry';
import { DEFAULT_REALISM } from '../src/physics/types';
import { planSegmentAStar } from '../src/planner/astar';
import { runControllerBenchmark } from '../src/planner/benchmark';
import { MinSnapTrajectory } from '../src/planner/minSnap';
import { defaultMissionForVehicle } from '../src/planner/presets';
import type { Obstacle } from '../src/planner/types';
import { GhostRecorder } from '../src/state/ghost';
import { decodeShareHash, encodeShareHash } from '../src/state/shareUrl';

describe('A* Obstacle-Aware Planner', () => {
  it('routes cleanly around a blocking pylon', () => {
    const obs: Obstacle[] = [
      { id: 'p1', kind: 'cylinder', centerXy: [0, 0], radius: 2.0, zMin: 0, zMax: 10 },
    ];
    const path = planSegmentAStar([-10, 0, 3], [10, 0, 3], obs, 1.0, 0.8);
    expect(path.length).toBeGreaterThan(2);
    // Verify intermediate waypoints clear the cylinder
    for (let i = 1; i < path.length - 1; i++) {
      const p = path[i]!;
      expect(Math.hypot(p[0], p[1])).toBeGreaterThan(2.5);
    }
  });
});

describe('MinSnapTrajectory', () => {
  it('interpolates every waypoint exactly and respects closed-loop periodicity', () => {
    const wps: [number, number, number][] = [
      [0, -10, 3],
      [12, 0, 4],
      [0, 10, 3.5],
      [-12, 0, 3],
    ];
    const traj = MinSnapTrajectory.build(wps, { vMax: 9, aMax: 10 }, true);

    for (let i = 0; i < wps.length; i++) {
      const t = traj.cumTimes[i]!;
      const ref = traj.flatReference(t, true);
      expect(ref.position[0]).toBeCloseTo(wps[i]![0], 3);
      expect(ref.position[1]).toBeCloseTo(wps[i]![1], 3);
      expect(ref.position[2]).toBeCloseTo(wps[i]![2], 3);
    }

    // Periodic continuity at t=0 and t=totalTime
    const r0 = traj.flatReference(0, true);
    const rEnd = traj.flatReference(traj.totalTime, true);
    expect(rEnd.velocity[0]).toBeCloseTo(r0.velocity[0], 3);
    expect(rEnd.velocity[1]).toBeCloseTo(r0.velocity[1], 3);
    expect(rEnd.acceleration[0]).toBeCloseTo(r0.acceleration[0], 2);
  });
});

describe('Controller Benchmark Runner', () => {
  it('evaluates all 4 multirotor autonomous controllers on a mission', () => {
    const traj = MinSnapTrajectory.build(
      [
        [0, 0, 3],
        [10, 0, 3.5],
        [10, 8, 3],
        [0, 8, 3.5],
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
      rec.record(i * 0.1, [i, 0, 3], [1, 0, 0, 0]);
    }
    const ghost = rec.commitAsGhost('NMPC');
    expect(ghost).not.toBeNull();
    const mid = rec.sampleGhostAt(0.55, false);
    expect(mid).not.toBeNull();
    expect(mid!.position[0]).toBeCloseTo(5.5, 1);
  });
});
