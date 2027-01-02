import type { VehicleKind } from '../airframes/specs';
import { CascadeController } from './cascade';
import { FixedWingL1TecsController, FixedWingNaivePidController } from './fixedWing';
import { GeometricController } from './geometric';
import { FixedWingManualController, MultirotorManualController } from './manual';
import { MPPIController } from './mppi';
import { NMPCController } from './nmpc';
import {
  defaultGainsFor,
  type ControllerId,
  type FlightController,
  type GainValues,
} from './types';

export interface TuningPreset {
  readonly id: string;
  readonly label: string;
  readonly controllerId: ControllerId;
  readonly description: string;
  readonly gains: Partial<GainValues>;
}

export function createControllerInstance(id: ControllerId): FlightController {
  switch (id) {
    case 'quad_manual_angle':
      return new MultirotorManualController('angle');
    case 'quad_manual_acro':
      return new MultirotorManualController('acro');
    case 'quad_manual_velocity':
      return new MultirotorManualController('velocity');
    case 'quad_cascade':
      return new CascadeController();
    case 'quad_geometric':
      return new GeometricController();
    case 'quad_nmpc':
      return new NMPCController();
    case 'quad_mppi':
      return new MPPIController();
    case 'wing_manual':
      return new FixedWingManualController('manual');
    case 'wing_stabilize':
      return new FixedWingManualController('stabilize');
    case 'wing_l1_tecs':
      return new FixedWingL1TecsController();
    case 'wing_naive_pid':
      return new FixedWingNaivePidController();
  }
}

export const ALL_CONTROLLER_IDS: readonly ControllerId[] = [
  'quad_nmpc',
  'quad_geometric',
  'quad_cascade',
  'quad_mppi',
  'quad_manual_angle',
  'quad_manual_acro',
  'quad_manual_velocity',
  'wing_l1_tecs',
  'wing_naive_pid',
  'wing_stabilize',
  'wing_manual',
];

export const CONTROLLER_CATALOG: Readonly<Record<ControllerId, FlightController>> = Object.fromEntries(
  ALL_CONTROLLER_IDS.map((id) => [id, createControllerInstance(id)]),
) as Record<ControllerId, FlightController>;

export function controllersForKind(kind: VehicleKind): FlightController[] {
  return ALL_CONTROLLER_IDS.map((id) => CONTROLLER_CATALOG[id]).filter((c) => c.kind === kind);
}

export function defaultControllerForKind(kind: VehicleKind, autonomous = true): ControllerId {
  if (kind === 'multirotor') {
    return autonomous ? 'quad_nmpc' : 'quad_manual_angle';
  }
  return autonomous ? 'wing_l1_tecs' : 'wing_stabilize';
}

export function createInitialGainsMap(): Record<ControllerId, GainValues> {
  const out = {} as Record<ControllerId, GainValues>;
  for (const id of ALL_CONTROLLER_IDS) {
    out[id] = defaultGainsFor(CONTROLLER_CATALOG[id]);
  }
  return out;
}

export const TUNING_PRESETS: readonly TuningPreset[] = [
  {
    id: 'crisp_race',
    label: 'Crisp Race (NMPC)',
    controllerId: 'quad_nmpc',
    description: 'Tight racing yaw alignment + snappy position tracking.',
    gains: { horizon: 14, q_pos: 38, q_vel: 4.5, q_yaw: 10, r_rate: 0.25, r_yaw_rate: 0.1, k_rate: 24 },
  },
  {
    id: 'sloppy_pid',
    label: 'Sloppy / Underdamped PID',
    controllerId: 'quad_cascade',
    description: 'Low damping and wide tilt — clearly shows overshoot on turns.',
    gains: { kp_pos: 6.5, kd_pos: 1.4, k_att: 4.5, k_rate: 12.0, max_tilt_deg: 60 },
  },
  {
    id: 'ringing_pid',
    label: 'High-Gain Ringing',
    controllerId: 'quad_cascade',
    description: 'Pushes k_rate near the 20 ms motor lag corner to demonstrate oscillation.',
    gains: { kp_pos: 5.0, kd_pos: 3.5, k_att: 15.0, k_rate: 42.0, max_tilt_deg: 55 },
  },
  {
    id: 'agro_geometric',
    label: 'Aggressive SE(3)',
    controllerId: 'quad_geometric',
    description: 'High-bandwidth Lee et al. tracking with jerk FF + gyro compensation.',
    gains: { omega_pos: 3.6, zeta_pos: 0.85, omega_att: 15.5, zeta_att: 0.8, jerk_ff: 1, gyro_comp: 1 },
  },
  {
    id: 'mppi_dodge',
    label: 'MPPI Obstacle Dodger',
    controllerId: 'quad_mppi',
    description: 'Wide exploration noise + strong SDF obstacle repulsion.',
    gains: { samples: 160, horizon: 15, sigma: 5.5, temperature: 0.2, obs_weight: 220, obs_margin: 1.2 },
  },
  {
    id: 'high_wind_tecs',
    label: 'High-Wind L1 + TECS',
    controllerId: 'wing_l1_tecs',
    description: 'Higher cruise speed and tighter L1 lookahead for crosswind ridge carving.',
    gains: { cruise_airspeed: 20.5, l1_distance: 20, max_bank_deg: 58, tecs_kp_thr: 0.22, tecs_kp_pitch: 0.06 },
  },
  {
    id: 'stall_demo_pid',
    label: 'Naive Climb (vs TECS)',
    controllerId: 'wing_naive_pid',
    description: 'Aggressive altitude-to-pitch loop — watch airspeed drop on climbs.',
    gains: { cruise_airspeed: 15.0, kp_alt_pitch: 0.18, kp_spd_thr: 0.2, l1_distance: 24 },
  },
];
