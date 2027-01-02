import { DEG2RAD, type Vec3 } from '../math/vec3';

/**
 * Seeded Gauss-Markov wind turbulence + steady wind field (ENU, m/s).
 * Deterministic when reset with the same seed so benchmarks are repeatable.
 */
export class WindModel {
  private state: Vec3 = [0, 0, 0];
  private rngState = 0x12345678;

  reset(seed = 0x12345678): void {
    this.state = [0, 0, 0];
    this.rngState = seed >>> 0;
  }

  private nextGaussian(): number {
    // Box-Muller with fast xorshift32 PRNG
    const u1 = Math.max(1e-7, this.nextUniform());
    const u2 = this.nextUniform();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }

  private nextUniform(): number {
    let x = this.rngState;
    x ^= x << 13;
    x ^= x >>> 17;
    x ^= x << 5;
    this.rngState = x >>> 0;
    return (this.rngState + 0.5) / 4294967296;
  }

  step(dt: number, steadySpeed: number, dirDeg: number, gustRms: number): Vec3 {
    const rad = dirDeg * DEG2RAD;
    const sx = steadySpeed * Math.cos(rad);
    const sy = steadySpeed * Math.sin(rad);

    if (gustRms <= 1e-4) {
      this.state[0] = 0;
      this.state[1] = 0;
      this.state[2] = 0;
      return [sx, sy, 0];
    }

    const tau = 1.6;
    const alpha = Math.exp(-dt / tau);
    const sigma = gustRms * Math.sqrt(Math.max(0, 1 - alpha * alpha));
    this.state[0] = alpha * this.state[0] + sigma * this.nextGaussian();
    this.state[1] = alpha * this.state[1] + sigma * this.nextGaussian();
    this.state[2] = alpha * this.state[2] + 0.35 * sigma * this.nextGaussian();

    return [sx + this.state[0], sy + this.state[1], this.state[2]];
  }
}
