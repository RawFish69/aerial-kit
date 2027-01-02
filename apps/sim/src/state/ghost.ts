import { qNormalize, type Quat, type Vec3 } from '../math/vec3';

export interface GhostSample {
  t: number;
  position: Vec3;
  quat: Quat;
}

export interface GhostRun {
  readonly label: string;
  readonly durationS: number;
  readonly samples: readonly GhostSample[];
}

/**
 * Records periodic pose keyframes of the current run so the user can race a
 * translucent ghost of a previous controller (e.g. Cascade PID vs NMPC) or their best lap.
 */
export class GhostRecorder {
  private current: GhostSample[] = [];
  private savedGhost: GhostRun | null = null;
  private lastSampleT = -999;
  private readonly sampleInterval = 0.05; // 20 Hz keyframes

  startNewRun(): void {
    this.current = [];
    this.lastSampleT = -999;
  }

  record(t: number, position: Vec3, quat: Quat): void {
    if (t - this.lastSampleT < this.sampleInterval) return;
    if (this.current.length > 2400) return; // cap at 2 minutes
    this.lastSampleT = t;
    this.current.push({
      t,
      position: [position[0], position[1], position[2]],
      quat: [quat[0], quat[1], quat[2], quat[3]],
    });
  }

  /** Promote the current recording into the active ghost to race against. */
  commitAsGhost(label: string): GhostRun | null {
    if (this.current.length < 10) return this.savedGhost;
    const last = this.current[this.current.length - 1]!;
    this.savedGhost = {
      label,
      durationS: last.t,
      samples: this.current.map((s) => ({
        t: s.t,
        position: [s.position[0], s.position[1], s.position[2]],
        quat: [s.quat[0], s.quat[1], s.quat[2], s.quat[3]],
      })),
    };
    return this.savedGhost;
  }

  getGhost(): GhostRun | null {
    return this.savedGhost;
  }

  clearGhost(): void {
    this.savedGhost = null;
  }

  sampleGhostAt(t: number, loop = true): { position: Vec3; quat: Quat } | null {
    const g = this.savedGhost;
    if (!g || g.samples.length < 2 || g.durationS <= 0.05) return null;

    const queryT = loop ? ((t % g.durationS) + g.durationS) % g.durationS : Math.min(t, g.durationS);
    const samples = g.samples;

    // Binary search for bracketing samples
    let lo = 0;
    let hi = samples.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (samples[mid]!.t <= queryT) lo = mid;
      else hi = mid;
    }

    const a = samples[lo]!;
    const b = samples[hi]!;
    const span = Math.max(1e-6, b.t - a.t);
    const u = Math.max(0, Math.min(1, (queryT - a.t) / span));

    const position: Vec3 = [
      a.position[0] + (b.position[0] - a.position[0]) * u,
      a.position[1] + (b.position[1] - a.position[1]) * u,
      a.position[2] + (b.position[2] - a.position[2]) * u,
    ];

    // Shortest-arc nlerp for quaternion
    let dot = a.quat[0] * b.quat[0] + a.quat[1] * b.quat[1] + a.quat[2] * b.quat[2] + a.quat[3] * b.quat[3];
    const sign = dot < 0 ? -1 : 1;
    const quat = qNormalize([
      a.quat[0] + (sign * b.quat[0] - a.quat[0]) * u,
      a.quat[1] + (sign * b.quat[1] - a.quat[1]) * u,
      a.quat[2] + (sign * b.quat[2] - a.quat[2]) * u,
      a.quat[3] + (sign * b.quat[3] - a.quat[3]) * u,
    ]);
    return { position, quat };
  }
}
