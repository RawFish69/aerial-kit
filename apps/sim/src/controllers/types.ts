import type { AirframeSpec, VehicleKind } from '../airframes/specs';
import type { Vec3 } from '../math/vec3';
import type { SimState, Wrench } from '../physics/types';
import type { FlatReference, Obstacle } from '../planner/types';

export interface StickInput {
  /** Roll stick [-1..+1] (+1 = right) */
  roll: number;
  /** Pitch stick [-1..+1] (+1 = forward / nose down on quad, nose down on wing) */
  pitch: number;
  /** Yaw stick [-1..+1] (+1 = right / CW seen from above) */
  yaw: number;
  /** Throttle stick [0..1] (0.5 = hover/mid) */
  throttle: number;
}

export interface GainDef {
  readonly key: string;
  readonly label: string;
  readonly unit?: string;
  readonly min: number;
  readonly max: number;
  readonly step: number;
  readonly defaultValue: number;
  readonly type?: 'number' | 'toggle';
  readonly description?: string;
}

export type GainValues = Record<string, number>;

export interface ControllerDebugOverlay {
  /** Planned receding-horizon curve (NMPC / MPPI nominal), world ENU points. */
  plannedPathEnu?: Vec3[];
  /** Candidate trajectory fan (MPPI rollouts), each a small polyline in ENU. */
  candidatePathsEnu?: Vec3[][];
  /** Desired thrust or lookahead vector from aircraft position (ENU). */
  vectorOriginEnu?: Vec3;
  vectorTargetEnu?: Vec3;
  vectorLabel?: string;
}

export interface ControllerOutput {
  wrench: Wrench;
  solveMs: number;
  debug?: ControllerDebugOverlay;
  /** Optional summary stats (e.g., MPPI ESS, NMPC iterations). */
  meta?: Record<string, number | string>;
}

export interface ControllerContext {
  state: SimState;
  spec: AirframeSpec;
  dt: number;
  gains: GainValues;
  sticks: StickInput;
  /** Autonomous trajectory reference (used by autonomous controllers). */
  ref: FlatReference;
  /** Reference evaluator over a future horizon (used by NMPC and MPPI). */
  evalRefAt?: (tFuture: number) => FlatReference;
  /** Scene obstacles for reactive obstacle avoidance (used by MPPI). */
  obstacles?: readonly Obstacle[];
}

export type ControllerId =
  | 'quad_manual_angle'
  | 'quad_manual_acro'
  | 'quad_manual_velocity'
  | 'quad_cascade'
  | 'quad_geometric'
  | 'quad_nmpc'
  | 'quad_mppi'
  | 'wing_manual'
  | 'wing_stabilize'
  | 'wing_l1_tecs'
  | 'wing_naive_pid';

export interface FlightController {
  readonly id: ControllerId;
  readonly name: string;
  readonly shortName: string;
  readonly kind: VehicleKind;
  readonly isManual: boolean;
  readonly summary: string;
  readonly gains: readonly GainDef[];
  reset(): void;
  step(ctx: ControllerContext): ControllerOutput;
}

export function defaultGainsFor(ctrl: FlightController): GainValues {
  const out: GainValues = {};
  for (const g of ctrl.gains) {
    out[g.key] = g.defaultValue;
  }
  return out;
}
