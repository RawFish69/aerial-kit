import type { ControllerId } from '../controllers/types';
import type { BenchmarkRow } from '../planner/benchmark';

interface Props {
  rows: readonly BenchmarkRow[];
  vehicleLabel: string;
  missionName: string;
  activeControllerId: ControllerId;
  onSelectController: (id: ControllerId) => void;
  onClose: () => void;
}

export function BenchmarkModal({
  rows,
  vehicleLabel,
  missionName,
  activeControllerId,
  onSelectController,
  onClose,
}: Props) {
  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card" onClick={(e) => e.stopPropagation()}>
        <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
          <div>
            <h3 style={{ margin: 0, fontSize: 16 }}>
              Controller Benchmark — {vehicleLabel}
            </h3>
            <div style={{ color: 'var(--ink-faint)', fontSize: 12, marginTop: 2 }}>
              Headless 200 Hz evaluation on &ldquo;{missionName}&rdquo; using your current path, gains, and wind/fault settings.
            </div>
          </div>
          <button className="sim-btn" onClick={onClose}>
            Close
          </button>
        </div>

        <table className="bench-table">
          <thead>
            <tr>
              <th>Rank</th>
              <th>Controller</th>
              <th>RMS Error</th>
              <th>Max Error</th>
              <th>Motor Sat</th>
              <th>Mean Solve</th>
              <th>Status</th>
              <th></th>
            </tr>
          </thead>
          <tbody>
            {rows.map((r, idx) => (
              <tr key={r.controllerId}>
                <td>#{idx + 1}</td>
                <td style={{ fontWeight: 700, fontFamily: 'var(--font)' }}>
                  {r.controllerName}
                </td>
                <td style={{ color: idx === 0 && !r.crashed ? 'var(--ok)' : 'var(--ink)' }}>
                  {r.rmsErrorM.toFixed(2)} m
                </td>
                <td>{r.maxErrorM.toFixed(2)} m</td>
                <td>{r.motorSatPct.toFixed(1)}%</td>
                <td>{r.meanSolveMs.toFixed(2)} ms</td>
                <td>
                  {r.crashed ? (
                    <span style={{ color: 'var(--danger)' }}>CRASHED</span>
                  ) : r.stallEvents > 0 ? (
                    <span style={{ color: 'var(--warn)' }}>STALL ({r.stallEvents})</span>
                  ) : (
                    <span style={{ color: 'var(--ok)' }}>OK ({r.durationS}s)</span>
                  )}
                </td>
                <td>
                  <button
                    className={`sim-btn sm ${r.controllerId === activeControllerId ? 'active' : ''}`}
                    onClick={() => {
                      onSelectController(r.controllerId);
                      onClose();
                    }}
                  >
                    {r.controllerId === activeControllerId ? 'Active' : 'Fly'}
                  </button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
}
