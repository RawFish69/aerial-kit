import type { Vec3 } from '../math/vec3';

/**
 * Airframe specifications derived directly from the repository YAML specs:
 * - `ak_q5_mk1`: `aerial_kit/airframes/multirotor_specs/fpv_quad_5in.yaml` (CAD `.msh` bundle `dc5`)
 * - `ak_w2_mk1`: `aerial_kit/airframes/twin_wing/twin_1104.yaml` (CAD `.msh` bundle `twin_1104`)
 * - `ak_w1_mk1`: `aerial_kit/airframes/single_wing/single_2205.yaml` (CAD `.msh` bundle `single_2205`)
 */

export type VehicleId = 'ak_q5_mk1' | 'ak_w2_mk1' | 'ak_w1_mk1';
export type VehicleKind = 'multirotor' | 'fixed_wing';

export interface RotorSpec {
  readonly name: string;
  readonly positionM: Vec3; // Body FLU metres
  readonly spin: 1 | -1; // +1 = CCW, -1 = CW
}

export interface MultirotorSpec {
  readonly id: 'ak_q5_mk1';
  readonly kind: 'multirotor';
  readonly label: string;
  readonly subtitle: string;
  readonly frame: 'flu';
  readonly cadBundle: 'dc5';
  readonly massKg: number;
  readonly inertiaKgM2: Vec3;
  readonly rotors: readonly RotorSpec[];
  readonly maxThrustPerMotorN: number;
  readonly motorTauS: number;
  readonly yawTorqueCoeffM: number;
  readonly propDiameterM: number;
  readonly linearDrag: Vec3;
  readonly groundEffect: boolean;
  readonly batteryCells: number;
  readonly batteryCapacityMah: number;
  readonly batteryInternalResOhm: number;
  readonly cellFullV: number;
  readonly cellEmptyV: number;
  readonly cameraPosM: Vec3;
  readonly cameraUptiltDeg: number;
  readonly cameraFovDeg: number;
  readonly defaults: {
    readonly kAtt: number;
    readonly kRate: number;
    readonly maxTiltDeg: number;
    readonly maxAngleDeg: number;
    readonly acroRateDegS: number;
    readonly yawRateDegS: number;
    readonly maxSpeedMps: number;
    readonly maxClimbMps: number;
    readonly maxAccelMps2: number;
  };
}

export interface WingMotorSpec {
  readonly positionM: Vec3; // Body FRD metres
  readonly spin: 1 | -1;
}

export interface FixedWingSpec {
  readonly id: 'ak_w2_mk1' | 'ak_w1_mk1';
  readonly kind: 'fixed_wing';
  readonly label: string;
  readonly subtitle: string;
  readonly frame: 'frd';
  readonly cadBundle: 'twin_1104' | 'single_2205';
  readonly massKg: number;
  readonly inertiaKgM2: Vec3;
  readonly wingAreaM2: number;
  readonly wingspanM: number;
  readonly meanChordM: number;
  readonly aero: {
    readonly cl0: number;
    readonly clAlpha: number;
    readonly alphaStallRad: number;
    readonly stallBlendRate: number;
    readonly cd0: number;
    readonly kInduced: number;
    readonly cm0: number;
    readonly cmAlpha: number;
    readonly cmQ: number;
    readonly cmDeltaE: number;
    readonly clBeta: number;
    readonly clP: number;
    readonly clDeltaA: number;
    readonly cnBeta: number;
    readonly cnR: number;
  };
  readonly propulsion: {
    readonly maxThrustPerMotorN: number;
    readonly thrustTauS: number;
    readonly motors: readonly WingMotorSpec[];
    readonly reactionTorquePerN: number;
    readonly propWashGain: number;
    readonly enableReactionTorque: boolean;
    readonly enablePropWash: boolean;
    readonly enableThrustOffset: boolean;
  };
  readonly elevons: {
    readonly maxDeflectionRad: number;
    readonly servoTauS: number;
    /** Two points defining the right elevon hinge axis in FRD metres; left is mirrored across Y. */
    readonly rightHingePointsFrd: readonly [Vec3, Vec3];
  };
  readonly cameraPosM: Vec3; // FRD metres
  readonly cameraFovDeg: number;
  readonly envelope: {
    readonly cruiseAirspeedMps: number;
    readonly minAirspeedMps: number;
    readonly maxAirspeedMps: number;
    readonly maxBankDeg: number;
    readonly trimThrottleN: number;
  };
}

export type AirframeSpec = MultirotorSpec | FixedWingSpec;

export const AK_Q5_MK1: MultirotorSpec = {
  id: 'ak_q5_mk1',
  kind: 'multirotor',
  label: 'AK Q5 Mk1',
  subtitle: '5" 6S FPV Quadrotor (CAD)',
  frame: 'flu',
  cadBundle: 'dc5',
  massKg: 0.6432,
  inertiaKgM2: [0.002161, 0.002083, 0.003795],
  // Betaflight / firmware quad-X order, FLU (+X fwd, +Y left, +Z up)
  rotors: [
    { name: 'rear_right', positionM: [-0.07313, -0.086, 0.00269], spin: -1 },
    { name: 'front_right', positionM: [0.06887, -0.112, 0.00269], spin: 1 },
    { name: 'rear_left', positionM: [-0.07313, 0.086, 0.00269], spin: 1 },
    { name: 'front_left', positionM: [0.06887, 0.112, 0.00269], spin: -1 },
  ],
  maxThrustPerMotorN: 14.0,
  motorTauS: 0.02,
  yawTorqueCoeffM: 0.012,
  propDiameterM: 0.12954,
  linearDrag: [0.08, 0.08, 0.12],
  groundEffect: true,
  batteryCells: 6,
  batteryCapacityMah: 1300,
  batteryInternalResOhm: 0.025,
  cellFullV: 4.2,
  cellEmptyV: 3.5,
  cameraPosM: [0.09687, 0.0, -0.00581],
  cameraUptiltDeg: 25,
  cameraFovDeg: 90,
  defaults: {
    kAtt: 8.0,
    kRate: 22.0,
    maxTiltDeg: 60.0,
    maxAngleDeg: 55.0,
    acroRateDegS: 540.0,
    yawRateDegS: 320.0,
    maxSpeedMps: 20.0,
    maxClimbMps: 8.0,
    maxAccelMps2: 14.0,
  },
};

export const AK_W2_MK1: FixedWingSpec = {
  id: 'ak_w2_mk1',
  kind: 'fixed_wing',
  label: 'AK W2 Mk1',
  subtitle: '240 mm Twin-1104 Pusher Wing (CAD)',
  frame: 'frd',
  cadBundle: 'twin_1104',
  massKg: 0.174,
  inertiaKgM2: [4.4e-4, 6.3e-4, 1.0e-3],
  wingAreaM2: 0.0274,
  wingspanM: 0.240,
  meanChordM: 0.114,
  aero: {
    cl0: 0.05,
    clAlpha: 2.8,
    alphaStallRad: (15.0 * Math.PI) / 180,
    stallBlendRate: 25.0,
    cd0: 0.06,
    kInduced: 0.18,
    cm0: 0.027,
    cmAlpha: -0.22,
    cmQ: -2.0,
    cmDeltaE: 0.22,
    clBeta: -0.05,
    clP: -0.20,
    clDeltaA: 0.08,
    cnBeta: 0.04,
    cnR: -0.04,
  },
  propulsion: {
    maxThrustPerMotorN: 1.0,
    thrustTauS: 0.04,
    motors: [
      { positionM: [-0.109, -0.036, -0.0065], spin: -1 }, // left
      { positionM: [-0.109, 0.036, -0.0065], spin: 1 }, // right
    ],
    reactionTorquePerN: 0.0,
    propWashGain: 0.0,
    enableReactionTorque: false,
    enablePropWash: false,
    enableThrustOffset: true,
  },
  elevons: {
    maxDeflectionRad: (20.0 * Math.PI) / 180,
    servoTauS: 0.025,
    rightHingePointsFrd: [
      [-0.0591, 0.0488, 0.0015],
      [-0.0851, 0.116, 0.0015],
    ],
  },
  cameraPosM: [0.148, 0.0, -0.004],
  cameraFovDeg: 95,
  envelope: {
    cruiseAirspeedMps: 16.0,
    minAirspeedMps: 11.5,
    maxAirspeedMps: 26.0,
    maxBankDeg: 55.0,
    trimThrottleN: 0.45,
  },
};

export const AK_W1_MK1: FixedWingSpec = {
  id: 'ak_w1_mk1',
  kind: 'fixed_wing',
  label: 'AK W1 Mk1',
  subtitle: '434 mm Single-2205 Pusher Wing (CAD)',
  frame: 'frd',
  cadBundle: 'single_2205',
  massKg: 0.60,
  inertiaKgM2: [3.8e-3, 4.3e-3, 7.5e-3],
  wingAreaM2: 0.060,
  wingspanM: 0.434,
  meanChordM: 0.138,
  aero: {
    cl0: 0.06,
    clAlpha: 3.6,
    alphaStallRad: (14.0 * Math.PI) / 180,
    stallBlendRate: 25.0,
    cd0: 0.045,
    kInduced: 0.11,
    cm0: 0.026,
    cmAlpha: -0.29,
    cmQ: -3.5,
    cmDeltaE: 0.45,
    clBeta: -0.05,
    clP: -0.30,
    clDeltaA: 0.09,
    cnBeta: 0.05,
    cnR: -0.05,
  },
  propulsion: {
    maxThrustPerMotorN: 7.0,
    thrustTauS: 0.05,
    motors: [{ positionM: [-0.091, 0.0, -0.0084], spin: 1 }],
    reactionTorquePerN: 0.010,
    propWashGain: 0.05,
    enableReactionTorque: true,
    enablePropWash: true,
    enableThrustOffset: true,
  },
  elevons: {
    maxDeflectionRad: (20.0 * Math.PI) / 180,
    servoTauS: 0.03,
    rightHingePointsFrd: [
      [-0.0893, 0.071, 0.004],
      [-0.1536, 0.205, 0.004],
    ],
  },
  cameraPosM: [0.184, 0.0, -0.005],
  cameraFovDeg: 95,
  envelope: {
    cruiseAirspeedMps: 19.0,
    minAirspeedMps: 14.0,
    maxAirspeedMps: 30.0,
    maxBankDeg: 50.0,
    trimThrottleN: 1.6,
  },
};

export const AIRFRAMES: Readonly<Record<VehicleId, AirframeSpec>> = {
  ak_q5_mk1: AK_Q5_MK1,
  ak_w2_mk1: AK_W2_MK1,
  ak_w1_mk1: AK_W1_MK1,
};

export const VEHICLE_LIST: readonly AirframeSpec[] = [AK_Q5_MK1, AK_W2_MK1, AK_W1_MK1];
