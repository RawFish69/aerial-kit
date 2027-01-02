export interface ScopePoint {
  t: number;
  trackErr: number;
  speed: number;
  maxMotor: number;
}

interface Props {
  samples: readonly ScopePoint[];
}

function buildPolyline(
  samples: readonly ScopePoint[],
  accessor: (p: ScopePoint) => number,
  maxVal: number,
  w: number,
  h: number,
): string {
  if (samples.length < 2) return '';
  const n = samples.length;
  const pts: string[] = [];
  for (let i = 0; i < n; i++) {
    const x = (i / (n - 1)) * w;
    const v = Math.max(0, Math.min(maxVal, accessor(samples[i]!)));
    const y = h - (v / maxVal) * (h - 6) - 3;
    pts.push(`${x.toFixed(1)},${y.toFixed(1)}`);
  }
  return pts.join(' ');
}

export function MiniScope({ samples }: Props) {
  const w = 290;
  const h = 84;
  const last = samples[samples.length - 1];
  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: 4 }}>
      <div style={{ display: 'flex', gap: 10, fontSize: 10.5, fontFamily: 'var(--mono)' }}>
        <span style={{ color: '#38bdf8' }}>
          Err {last ? last.trackErr.toFixed(2) : '0.00'}m
        </span>
        <span style={{ color: '#34d399' }}>
          Spd {last ? last.speed.toFixed(1) : '0.0'}m/s
        </span>
        <span style={{ color: '#f97316' }}>
          Mot {last ? Math.round(last.maxMotor * 100) : 0}%
        </span>
      </div>
      <svg
        width="100%"
        viewBox={`0 0 ${w} ${h}`}
        style={{
          background: 'rgba(0,0,0,0.22)',
          borderRadius: 6,
          border: '1px solid var(--border)',
        }}
      >
        <line x1={0} y1={h * 0.5} x2={w} y2={h * 0.5} stroke="rgba(148,163,184,0.16)" strokeDasharray="3 3" />
        <polyline
          fill="none"
          stroke="#38bdf8"
          strokeWidth={1.6}
          points={buildPolyline(samples, (p) => p.trackErr, 6.0, w, h)}
        />
        <polyline
          fill="none"
          stroke="#34d399"
          strokeWidth={1.4}
          points={buildPolyline(samples, (p) => p.speed, 26.0, w, h)}
        />
        <polyline
          fill="none"
          stroke="#f97316"
          strokeWidth={1.3}
          points={buildPolyline(samples, (p) => p.maxMotor, 1.0, w, h)}
        />
      </svg>
    </div>
  );
}
