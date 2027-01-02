/**
 * Dense linear algebra helpers for Minimum-Snap KKT solves and iLQR NMPC.
 * Uses flat row-major Float64Arrays for speed and low GC pressure.
 */

/** Solve A * x = b (n x n) in-place using Gaussian elimination with partial pivoting. */
export function solveLinearSystem(A: Float64Array, b: Float64Array, n: number): Float64Array {
  const M = new Float64Array(A);
  const rhs = new Float64Array(b);

  for (let k = 0; k < n; k++) {
    let pivotRow = k;
    let maxAbs = Math.abs(M[k * n + k]!);
    for (let i = k + 1; i < n; i++) {
      const v = Math.abs(M[i * n + k]!);
      if (v > maxAbs) {
        maxAbs = v;
        pivotRow = i;
      }
    }
    if (maxAbs < 1e-14) {
      // Tiny Tikhonov fallback on singular pivot to stay finite.
      M[k * n + k] = M[k * n + k]! + 1e-12;
    } else if (pivotRow !== k) {
      for (let j = k; j < n; j++) {
        const tmp = M[k * n + j]!;
        M[k * n + j] = M[pivotRow * n + j]!;
        M[pivotRow * n + j] = tmp;
      }
      const tmpB = rhs[k]!;
      rhs[k] = rhs[pivotRow]!;
      rhs[pivotRow] = tmpB;
    }

    const diag = M[k * n + k]!;
    for (let i = k + 1; i < n; i++) {
      const factor = M[i * n + k]! / diag;
      if (factor === 0) continue;
      M[i * n + k] = 0;
      for (let j = k + 1; j < n; j++) {
        M[i * n + j] = M[i * n + j]! - factor * M[k * n + j]!;
      }
      rhs[i] = rhs[i]! - factor * rhs[k]!;
    }
  }

  const x = new Float64Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let sum = rhs[i]!;
    for (let j = i + 1; j < n; j++) {
      sum -= M[i * n + j]! * x[j]!;
    }
    x[i] = sum / M[i * n + i]!;
  }
  return x;
}

/**
 * Solve 4x4 symmetric positive definite system (H * x = b) with Cholesky,
 * falling back to regularized Gaussian elimination if not SPD.
 */
export function solve4x4(H: Float64Array, b: Float64Array, out: Float64Array): boolean {
  // Cholesky L * L^T = H for n=4
  const L = new Float64Array(16);
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j <= i; j++) {
      let sum = H[i * 4 + j]!;
      for (let k = 0; k < j; k++) {
        sum -= L[i * 4 + k]! * L[j * 4 + k]!;
      }
      if (i === j) {
        if (sum <= 1e-12 || !Number.isFinite(sum)) return false;
        L[i * 4 + j] = Math.sqrt(sum);
      } else {
        L[i * 4 + j] = sum / L[j * 4 + j]!;
      }
    }
  }
  // Forward substitution L y = b
  const y = new Float64Array(4);
  for (let i = 0; i < 4; i++) {
    let sum = b[i]!;
    for (let k = 0; k < i; k++) sum -= L[i * 4 + k]! * y[k]!;
    y[i] = sum / L[i * 4 + i]!;
  }
  // Backward substitution L^T x = y
  for (let i = 3; i >= 0; i--) {
    let sum = y[i]!;
    for (let k = i + 1; k < 4; k++) sum -= L[k * 4 + i]! * out[k]!;
    out[i] = sum / L[i * 4 + i]!;
  }
  return true;
}

/** Solve 4x4 * 4xN matrix equation H * X = B using Cholesky. */
export function solve4x4Mat(
  H: Float64Array,
  B: Float64Array,
  cols: number,
  out: Float64Array,
): boolean {
  const L = new Float64Array(16);
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j <= i; j++) {
      let sum = H[i * 4 + j]!;
      for (let k = 0; k < j; k++) sum -= L[i * 4 + k]! * L[j * 4 + k]!;
      if (i === j) {
        if (sum <= 1e-12 || !Number.isFinite(sum)) return false;
        L[i * 4 + j] = Math.sqrt(sum);
      } else {
        L[i * 4 + j] = sum / L[j * 4 + j]!;
      }
    }
  }
  const y = new Float64Array(4);
  for (let c = 0; c < cols; c++) {
    for (let i = 0; i < 4; i++) {
      let sum = B[i * cols + c]!;
      for (let k = 0; k < i; k++) sum -= L[i * 4 + k]! * y[k]!;
      y[i] = sum / L[i * 4 + i]!;
    }
    for (let i = 3; i >= 0; i--) {
      let sum = y[i]!;
      for (let k = i + 1; k < 4; k++) sum -= L[k * 4 + i]! * out[k * cols + c]!;
      out[i * cols + c] = sum / L[i * 4 + i]!;
    }
  }
  return true;
}
