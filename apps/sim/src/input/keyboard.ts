import type { StickInput } from '../controllers/types';
import { clamp } from '../math/vec3';

/**
 * Mode 2 keyboard pilot input:
 * - W / S: throttle / climb (+ / -)
 * - A / D: yaw left / right
 * - ArrowUp / ArrowDown: pitch forward / back
 * - ArrowLeft / ArrowRight: roll left / right
 *
 * Smoothly filters digital keys so keyboard flying feels natural instead of jerky.
 */
export class KeyboardInput {
  private down = new Set<string>();
  private smoothRoll = 0;
  private smoothPitch = 0;
  private smoothYaw = 0;
  private wingThrottle = 0.55;
  private quadThrottle = 0.5;
  private active = false;

  readonly handleKeyDown = (ev: KeyboardEvent): void => {
    if (ev.target instanceof HTMLInputElement || ev.target instanceof HTMLTextAreaElement || ev.target instanceof HTMLSelectElement) {
      return;
    }
    const code = ev.code;
    if (
      code === 'KeyW' || code === 'KeyS' || code === 'KeyA' || code === 'KeyD' ||
      code === 'ArrowUp' || code === 'ArrowDown' || code === 'ArrowLeft' || code === 'ArrowRight'
    ) {
      ev.preventDefault();
      this.down.add(code);
      this.active = true;
    }
  };

  readonly handleKeyUp = (ev: KeyboardEvent): void => {
    this.down.delete(ev.code);
  };

  readonly handleBlur = (): void => {
    this.down.clear();
  };

  attach(): () => void {
    window.addEventListener('keydown', this.handleKeyDown);
    window.addEventListener('keyup', this.handleKeyUp);
    window.addEventListener('blur', this.handleBlur);
    return () => {
      window.removeEventListener('keydown', this.handleKeyDown);
      window.removeEventListener('keyup', this.handleKeyUp);
      window.removeEventListener('blur', this.handleBlur);
    };
  }

  hasFlightInput(): boolean {
    return this.down.size > 0;
  }

  resetThrottle(isFixedWing: boolean): void {
    this.wingThrottle = 0.55;
    this.quadThrottle = 0.5;
    this.smoothRoll = 0;
    this.smoothPitch = 0;
    this.smoothYaw = 0;
    this.active = false;
    void isFixedWing;
  }

  sample(dt: number, isFixedWing: boolean, isAcro: boolean): StickInput {
    const rawRoll = (this.down.has('ArrowRight') ? 1 : 0) - (this.down.has('ArrowLeft') ? 1 : 0);
    const rawPitch = (this.down.has('ArrowUp') ? 1 : 0) - (this.down.has('ArrowDown') ? 1 : 0);
    const rawYaw = (this.down.has('KeyD') ? 1 : 0) - (this.down.has('KeyA') ? 1 : 0);
    const rawThr = (this.down.has('KeyW') ? 1 : 0) - (this.down.has('KeyS') ? 1 : 0);

    const alpha = 1 - Math.exp(-14 * Math.min(0.05, dt));
    this.smoothRoll += alpha * (rawRoll - this.smoothRoll);
    this.smoothPitch += alpha * (rawPitch - this.smoothPitch);
    this.smoothYaw += alpha * (rawYaw - this.smoothYaw);

    let throttle: number;
    if (isFixedWing || isAcro) {
      // Sticky throttle slider for wings & acro mode
      const cur = isFixedWing ? this.wingThrottle : this.quadThrottle;
      const next = clamp(cur + rawThr * 0.65 * dt, 0, 1);
      if (isFixedWing) this.wingThrottle = next;
      else this.quadThrottle = next;
      throttle = next;
    } else {
      // Spring-centered climb-rate throttle for Angle/Velocity modes
      throttle = clamp(0.5 + rawThr * 0.42, 0, 1);
    }

    return {
      roll: this.smoothRoll,
      pitch: this.smoothPitch,
      yaw: this.smoothYaw,
      throttle,
    };
  }

  wasActivated(): boolean {
    return this.active;
  }
}
