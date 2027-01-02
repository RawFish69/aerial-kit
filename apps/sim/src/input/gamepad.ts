import type { StickInput } from '../controllers/types';
import { clamp } from '../math/vec3';

export type StickMode = 'mode2' | 'mode1';

export interface GamepadConfig {
  mode: StickMode;
  deadzone: number;
  invertRoll: boolean;
  invertPitch: boolean;
  invertYaw: boolean;
  invertThrottle: boolean;
  /** Standard gamepad (Xbox/PS) centers throttle at 0; RC USB HID uses -1..+1. */
  rcThrottleFullRange: boolean;
}

const STORAGE_KEY = 'aerialkit.sim.gamepad.v1';

export const DEFAULT_GAMEPAD_CONFIG: GamepadConfig = {
  mode: 'mode2',
  deadzone: 0.05,
  invertRoll: false,
  invertPitch: true, // Standard browser gamepad Y axis is -1 when pushed up
  invertYaw: false,
  invertThrottle: true,
  rcThrottleFullRange: false,
};

export function loadGamepadConfig(): GamepadConfig {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return { ...DEFAULT_GAMEPAD_CONFIG };
    const parsed = JSON.parse(raw) as Partial<GamepadConfig>;
    return { ...DEFAULT_GAMEPAD_CONFIG, ...parsed };
  } catch {
    return { ...DEFAULT_GAMEPAD_CONFIG };
  }
}

export function saveGamepadConfig(cfg: GamepadConfig): void {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(cfg));
  } catch {
    // Ignore storage errors in private mode
  }
}

export interface GamepadSnapshot {
  connected: boolean;
  name: string;
  sticks: StickInput;
  /** True if any stick is moved notably away from rest (for auto take-control). */
  activeInput: boolean;
}

function applyDeadzone(v: number, dz: number): number {
  const av = Math.abs(v);
  if (av <= dz) return 0;
  return Math.sign(v) * ((av - dz) / Math.max(1e-4, 1 - dz));
}

/**
 * Poll the browser Gamepad API for USB RC transmitters (EdgeTX / ExpressLRS HID)
 * or standard gamepads (Xbox / DualSense).
 */
export function pollGamepad(cfg: GamepadConfig): GamepadSnapshot {
  if (typeof navigator === 'undefined' || typeof navigator.getGamepads !== 'function') {
    return {
      connected: false,
      name: '',
      sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
      activeInput: false,
    };
  }

  const pads = navigator.getGamepads();
  let pad: Gamepad | null = null;
  for (let i = 0; i < pads.length; i++) {
    if (pads[i] && pads[i]!.connected) {
      pad = pads[i]!;
      break;
    }
  }
  if (!pad) {
    return {
      connected: false,
      name: '',
      sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0.5 },
      activeInput: false,
    };
  }

  const ax = pad.axes;
  // Standard mapping: Left stick = (ax[0], ax[1]), Right stick = (ax[2], ax[3])
  const lx = ax[0] ?? 0;
  const ly = ax[1] ?? 0;
  const rx = ax[2] ?? 0;
  const ry = ax[3] ?? 0;

  let rawRoll: number;
  let rawPitch: number;
  let rawYaw: number;
  let rawThr: number;

  if (cfg.mode === 'mode2') {
    rawYaw = lx;
    rawThr = ly;
    rawRoll = rx;
    rawPitch = ry;
  } else {
    // Mode 1: Left = Yaw + Pitch, Right = Roll + Throttle
    rawYaw = lx;
    rawPitch = ly;
    rawRoll = rx;
    rawThr = ry;
  }

  if (cfg.invertRoll) rawRoll = -rawRoll;
  if (cfg.invertPitch) rawPitch = -rawPitch;
  if (cfg.invertYaw) rawYaw = -rawYaw;
  if (cfg.invertThrottle) rawThr = -rawThr;

  const roll = clamp(applyDeadzone(rawRoll, cfg.deadzone), -1, 1);
  const pitch = clamp(applyDeadzone(rawPitch, cfg.deadzone), -1, 1);
  const yaw = clamp(applyDeadzone(rawYaw, cfg.deadzone), -1, 1);
  const thrNorm = cfg.rcThrottleFullRange
    ? clamp((rawThr + 1) * 0.5, 0, 1)
    : clamp(0.5 + applyDeadzone(rawThr, cfg.deadzone) * 0.5, 0, 1);

  const activeInput =
    Math.abs(roll) > 0.14 ||
    Math.abs(pitch) > 0.14 ||
    Math.abs(yaw) > 0.14 ||
    (!cfg.rcThrottleFullRange && Math.abs(thrNorm - 0.5) > 0.18);

  return {
    connected: true,
    name: pad.id.slice(0, 36),
    sticks: { roll, pitch, yaw, throttle: thrNorm },
    activeInput,
  };
}
