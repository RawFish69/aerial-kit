import { Button } from '@blueprintjs/core';
import { useEffect, useState } from 'react';
import type { ParameterRow, SessionSnapshot } from '../../session/types';
import { Notice, Panel, type ParameterActions } from '../panels';

/**
 * Which receiver channel does what.
 *
 * Every row here is a `*_channel` parameter the board itself reported, so a
 * firmware with more functions shows more rows and an older one shows fewer.
 * Nothing is kept on the page: choosing a channel is an ordinary parameter
 * write, and Save is the same `param save` as everywhere else.
 */

const LABELS: Readonly<Record<string, string>> = {
  arm_channel: 'Arm',
  mode_channel: 'Angle mode (self-level)',
  manual_channel: 'Manual (sticks straight to the servos)',
  velocity_channel: 'Velocity hold',
  mission_channel: 'Mission',
  launch_channel: 'Hand launch',
  ctrl_channel: 'Alternate controller',
};

/** Roll, pitch, throttle and yaw arrive on 1-4. A switch cannot be one. */
const FIRST_SWITCH_CHANNEL = 5;
/** The firmware's own threshold for "switch on" (`ak_rc_default_config`). */
const ON_ABOVE = 1300;
/** Detect: how far a channel must move to count, and how close it must come back. */
const MOVED = 300;
const RETURNED = 100;

/**
 * What the firmware's `ak_rc_decode` stops listening to when two of these four
 * share a channel. Arm and angle mode cancel each other; otherwise the later
 * one in this list is the one ignored.
 */
const FLIGHT_SWITCHES = ['arm_channel', 'mode_channel', 'velocity_channel', 'manual_channel'];

/** Why `name` may not join `other` on a channel, or null if it may. */
function sharing(name: string, other: string, channel: number): string | null {
  const taken = `Channel ${channel} already does ${LABELS[other] ?? other}.`;
  const a = FLIGHT_SWITCHES.indexOf(name);
  const b = FLIGHT_SWITCHES.indexOf(other);
  if (a >= 0 && b >= 0) {
    if (Math.max(a, b) === 1) return `${taken} The board ignores both when they share a channel.`;
    return `${taken} The board ignores ${LABELS[FLIGHT_SWITCHES[Math.max(a, b)]!]} when they share a channel.`;
  }
  // The board would accept this one. Arming and starting something else with
  // the same flip is refused here instead.
  if (name === 'arm_channel' || other === 'arm_channel') {
    return `${taken} This page does not let the arm switch do anything else, though the board would.`;
  }
  return null;
}

interface Detection {
  readonly name: string;
  readonly baseline: readonly number[];
  readonly moved: number | null;
}

export interface ModesProps {
  readonly snapshot: SessionSnapshot;
  readonly actions: ParameterActions;
  readonly busy: boolean;
  readonly onWatch: (on: boolean) => void;
  readonly onSave: () => void;
}

const valueOf = (row: ParameterRow): number => Number(row.edited ?? row.boardValue ?? 0);

export function ModesView({ snapshot, actions, busy, onWatch, onSave }: ModesProps) {
  const [detection, setDetection] = useState<Detection | null>(null);
  const [problem, setProblem] = useState<string | null>(null);

  useEffect(() => {
    onWatch(true);
    return () => onWatch(false);
  }, [onWatch]);

  const rows = snapshot.parameters.filter((row) => row.name.endsWith('_channel'));
  const state = snapshot.rc.state;
  // A link that has stopped framing leaves old numbers behind; only a decoded
  // frame is a switch position.
  const channels = state !== null && state.sticks.length > 0 && state.frames > 0 ? state.channels : [];
  const writable = snapshot.permission.allowed && !busy;

  /** Why this channel cannot be given to this function, or null if it can. */
  const refusal = (row: ParameterRow, channel: number, detected: boolean): string | null => {
    // Handing the arm function a switch that is already on could arm at once.
    // A detected switch has to be off for every function: one that was on when
    // Detect was pressed also "comes back" to on.
    if ((detected || row.name === 'arm_channel') && (channels[channel - 1] ?? 0) > ON_ABOVE) {
      return `Channel ${channel} is on right now. Switch it off before giving it to ${LABELS[row.name] ?? row.name}.`;
    }
    for (const other of rows) {
      if (other.index === row.index || valueOf(other) !== channel) continue;
      const why = sharing(row.name, other.name, channel);
      if (why !== null) return why;
    }
    return null;
  };

  const assign = (row: ParameterRow, channel: number, detected = false) => {
    const why = channel === 0 ? null : refusal(row, channel, detected);
    setProblem(why);
    if (why !== null) return;
    actions.edit(row.index, String(channel));
    actions.write(row.index);
  };

  useEffect(() => {
    if (detection === null || channels.length === 0) return;
    if (detection.baseline.length === 0) {
      setDetection({ ...detection, baseline: channels });
      return;
    }
    if (detection.moved === null) {
      const moved = channels.findIndex(
        (value, at) => at + 1 >= FIRST_SWITCH_CHANNEL && Math.abs(value - (detection.baseline[at] ?? value)) > MOVED,
      );
      if (moved >= 0) setDetection({ ...detection, moved });
      return;
    }
    // Assign only once the switch is back where it started, so nothing is ever
    // bound to a switch that is still on.
    const back = Math.abs((channels[detection.moved] ?? 0) - (detection.baseline[detection.moved] ?? 0)) < RETURNED;
    if (!back) return;
    const row = rows.find((candidate) => candidate.name === detection.name);
    setDetection(null);
    if (row !== undefined) assign(row, detection.moved + 1, true);
    // Runs once per receiver reading; the other values are read as they stand then.
  }, [snapshot.rc.atMs, detection]);

  if (rows.length === 0) {
    return (
      <Panel title="Switches">
        <p className="muted">The board has not reported any channel settings yet.</p>
      </Panel>
    );
  }

  return (
    <Panel
      title="Switches"
      note={snapshot.unsaved ? 'not saved yet' : undefined}
      actions={
        <Button intent={snapshot.unsaved ? 'primary' : 'none'} disabled={!writable || !snapshot.unsaved} onClick={onSave}>
          Save to board
        </Button>
      }
    >
      <p className="small muted">
        Take the propeller off first: flipping your arm switch here arms the board as it normally would. Press Detect,
        flip the switch on, then back off.
      </p>
      {!snapshot.permission.allowed && <Notice intent="warning">Settings are locked: {snapshot.permission.reason}</Notice>}
      {channels.length === 0 && (
        <Notice intent="none">No receiver signal, so Detect and the on/off lights are off. Turn your radio on.</Notice>
      )}
      {problem !== null && <Notice intent="warning" role="alert">{problem}</Notice>}
      <div className="modes">
        {rows.map((row) => {
          const label = LABELS[row.name] ?? row.name;
          const channel = valueOf(row);
          const optional = !(row.name === 'arm_channel' || row.name === 'mode_channel');
          const count = state?.channels.length || 8;
          const options = Array.from({ length: count - FIRST_SWITCH_CHANNEL + 1 }, (_, at) => FIRST_SWITCH_CHANNEL + at);
          if (optional) options.unshift(0);
          if (!options.includes(channel)) options.push(channel);
          const value = channel > 0 ? channels[channel - 1] : undefined;
          const detecting = detection?.name === row.name;
          return (
            <div className="mode-row" key={row.name} role="group" aria-label={label}>
              <strong>{label}</strong>
              <select
                aria-label={`${label} channel`}
                value={channel}
                disabled={!writable}
                onChange={(event) => assign(row, Number(event.target.value))}
              >
                {options.map((option) => (
                  <option key={option} value={option}>
                    {option === 0 ? 'Not used' : `Channel ${option}`}
                  </option>
                ))}
              </select>
              <Button
                disabled={!writable || channels.length === 0 || (detection !== null && !detecting)}
                active={detecting}
                onClick={() => {
                  setProblem(null);
                  setDetection(detecting ? null : { name: row.name, baseline: channels, moved: null });
                }}
              >
                {!detecting ? 'Detect' : detection?.moved == null ? 'Flip the switch on…' : 'Now flip it back…'}
              </Button>
              <span className={value !== undefined && value > ON_ABOVE ? 'mode-state on' : 'mode-state'}>
                {value === undefined ? '—' : value > ON_ABOVE ? 'ON' : 'off'}
              </span>
              {row.write !== null && row.write.applied !== true && row.write.notAppliedBecause !== undefined && (
                <span className="small muted mode-note">{row.write.notAppliedBecause}</span>
              )}
            </div>
          );
        })}
      </div>
    </Panel>
  );
}
