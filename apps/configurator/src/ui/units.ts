/**
 * Wire units, converted once.
 *
 * Every one of these is a place where the board's own scale and a screen's
 * scale could disagree, and where the disagreement is silent: a motor at full
 * output and a motor at a quarter output are the same shape of bar, and a gyro
 * bias in degrees per second divided by 57.3 is still a plausible number. Two
 * views doing the arithmetic separately is how they come to disagree, so the
 * arithmetic lives here once and both views import it.
 *
 * The firmware is the authority for each scale, and each one names its site.
 */

/**
 * STATUS carries each motor output as one byte, 0 to 254.
 *
 * `proto_status` writes `outputs->motor[i] * 254.0f + 0.5f` (`main.c`), and the
 * app's own `Status.motors` is documented as 0..254. It is **not** thousandths
 * and it is **not** 0..1000, so anything dividing it by 1000 draws full
 * throttle as 25%.
 */
export function motorLevel(value: number): number {
  return Math.max(0, Math.min(254, value)) / 254;
}
