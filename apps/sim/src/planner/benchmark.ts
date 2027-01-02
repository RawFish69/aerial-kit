import type { AirframeSpec, FixedWingSpec, MultirotorSpec } from '../airframes/specs';
import { createControllerInstance } from '../controllers/registry';
import type { ControllerId, GainValues } from '../controllers/types';
import { v3Norm, v3Sub } from '../math/vec3';
import { FixedWingPlant } from '../physics/fixedWing';
import { MultirotorPlant } from '../physics/multirotor';
import type { RealismConfig, TerrainHeightFn } from '../physics/types';
import type { MinSnapTrajectory } from './minSnap';
import type { Obstacle } from './types';

export interface BenchmarkRow {
  readonly controllerId: ControllerId;
  readonly controllerName: string;
  readonly durationS: number;
  readonly rmsErrorM: number;
  readonly maxErrorM: number;
  readonly motorSatPct: number;
  readonly meanSolveMs: number;
  readonly stallEvents: number;
  readonly crashed: boolean;
}

/**
 * Runs fast headless passes of every autonomous controller for the active airframe
 * on the user's current compiled trajectory and realism configuration.
 */
export function runControllerBenchmark(
  spec: AirframeSpec,
  trajectory: MinSnapTrajectory,
  obstacles: readonly Obstacle[],
  gainsMap: Record<ControllerId, GainValues>,
  realism: RealismConfig,
  terrainHeight: TerrainHeightFn,
): BenchmarkRow[] {
  const ids: ControllerId[] =
    spec.kind === 'multirotor'
      ? ['quad_cascade', 'quad_geometric', 'quad_nmpc', 'quad_mppi']
      : ['wing_l1_tecs', 'wing_naive_pid'];

  const dt = 0.005; // 200 Hz headless evaluation (fast & accurate)
  const simDuration = Math.min(26, Math.max(8, trajectory.totalTime));
  const steps = Math.round(simDuration / dt);
  const startRef = trajectory.flatReference(0, true);
  const startYaw = startRef.yaw ?? 0;

  const rows: BenchmarkRow[] = [];

  for (const id of ids) {
    const ctrl = createControllerInstance(id);
    const gains = gainsMap[id] ?? {};
    const sticks = { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 };

    let sumErrSq = 0;
    let maxErr = 0;
    let satSteps = 0;
    let totalSolveMs = 0;
    let solveSamples = 0;
    let stallEvents = 0;
    let crashed = false;

    if (spec.kind === 'multirotor') {
      const plant = new MultirotorPlant(spec as MultirotorSpec);
      plant.reset(startRef.position, startYaw, startRef.velocity, 0x42424242);

      for (let i = 0; i < steps; i++) {
        const sensed = plant.getSensedState(realism.imuDelayMs);
        const ref = trajectory.flatReference(sensed.t, true);
        const out = ctrl.step({
          state: sensed,
          spec,
          dt,
          gains,
          sticks,
          ref,
          evalRefAt: (tF) => trajectory.flatReference(tF, true),
          obstacles,
        });
        const next = plant.step(out.wrench, dt, realism, terrainHeight);

        const err = v3Norm(v3Sub(next.position, ref.position));
        sumErrSq += err * err;
        if (err > maxErr) maxErr = err;
        if (next.motorOutputs.some((m) => m >= 0.98)) satSteps++;
        totalSolveMs += out.solveMs;
        solveSamples++;
        if (next.crashed) {
          crashed = true;
          break;
        }
      }
    } else {
      const wingSpec = spec as FixedWingSpec;
      const plant = new FixedWingPlant(wingSpec);
      const v0 = wingSpec.envelope.cruiseAirspeedMps;
      plant.reset(
        startRef.position,
        startYaw,
        [v0 * Math.cos(startYaw), v0 * Math.sin(startYaw), 0],
        0x42424242,
      );

      for (let i = 0; i < steps; i++) {
        const sensed = plant.getSensedState(realism.imuDelayMs);
        const ref = trajectory.flatReference(sensed.t, true);
        const out = ctrl.step({
          state: sensed,
          spec,
          dt,
          gains,
          sticks,
          ref,
          evalRefAt: (tF) => trajectory.flatReference(tF, true),
          obstacles,
        });
        const next = plant.step(out.wrench, dt, realism, terrainHeight);

        const err = v3Norm(v3Sub(next.position, ref.position));
        sumErrSq += err * err;
        if (err > maxErr) maxErr = err;
        if (next.motorOutputs.some((m) => m >= 0.98)) satSteps++;
        if (next.stalled) stallEvents++;
        totalSolveMs += out.solveMs;
        solveSamples++;
        if (next.crashed) {
          crashed = true;
          break;
        }
      }
    }

    const n = Math.max(1, solveSamples);
    rows.push({
      controllerId: id,
      controllerName: ctrl.shortName,
      durationS: Number((n * dt).toFixed(2)),
      rmsErrorM: Number(Math.sqrt(sumErrSq / n).toFixed(2)),
      maxErrorM: Number(maxErr.toFixed(2)),
      motorSatPct: Number(((satSteps / n) * 100).toFixed(1)),
      meanSolveMs: Number((totalSolveMs / n).toFixed(3)),
      stallEvents,
      crashed,
    });
  }

  return rows.sort((a, b) => {
    if (a.crashed !== b.crashed) return a.crashed ? 1 : -1;
    return a.rmsErrorM - b.rmsErrorM;
  });
}
