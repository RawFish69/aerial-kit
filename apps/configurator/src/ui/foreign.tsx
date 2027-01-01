import { Button, HTMLTable } from '@blueprintjs/core';
import { useCallback, useState, useSyncExternalStore } from 'react';

import { FOREIGN_LIMITATIONS, type ForeignSetting, type ForeignSnapshot, type MspBoard } from '../session/foreign';
import { Panel, fmt } from './panels';

/**
 * A board that is not ours.
 *
 * It looks different from the AerialKit workspace on purpose, and not only
 * because there is less of it. The AerialKit page is built around writing — the
 * four facts, the gate, the staged values — and this page now writes too, but
 * against a board this app cannot reason about: it has no idea what a setting
 * *means* on that firmware, only what the board says it currently holds and
 * what range and type it reports. So the page is built around those two things
 * instead, and every write is followed by the board's own answer rather than by
 * this app's belief about the request it sent.
 *
 * **This page was read-only, and is not any more.** The header said so and the
 * tests asserted it; both were changed on the day the write half was built.
 * What survives is the part that was load-bearing: the armed banner is the same
 * component and the same three states as our own page, because a board whose
 * arming state is unknown has to look unknown here too — and here it gates
 * every write on the page.
 */

/** Why a write must not be sent right now, or null when it may be.
 *
 * The board's own armed state is the gate, and it is read from the board's
 * status frame rather than from anything a person typed. A *stale* state is
 * refused as well as an armed one: a status frame from four seconds ago is not
 * evidence that the aircraft is on the ground now, and this is the one place on
 * this page where being wrong moves a control surface. */
function writeBlockedBy(live: ForeignSnapshot['live']): string | null {
  if (live.armed === 'armed') return 'the aircraft is armed';
  if (live.stale || live.lastSeenMs === null) {
    return 'the armed state is stale, and stale is not disarmed';
  }
  if (live.armed !== 'disarmed') return 'the armed state is unknown';
  return null;
}

function useForeign(board: MspBoard | null): ForeignSnapshot | null {
  const subscribe = useCallback(
    (listener: () => void) => (board === null ? () => {} : board.subscribe(listener)),
    [board],
  );
  const get = useCallback(() => (board === null ? null : board.snapshot), [board]);
  return useSyncExternalStore(subscribe, get, get);
}

export function ForeignWorkspace({ board }: { board: MspBoard }) {
  const snapshot = useForeign(board);
  const [name, setName] = useState('');
  const [busy, setBusy] = useState(false);

  if (snapshot === null) return null;
  const { identity, live } = snapshot;

  const cls =
    live.armed === 'armed' ? 'is-armed' : live.armed === 'disarmed' ? 'is-disarmed' : 'is-unknown';
  const word =
    live.armed === 'armed'
      ? 'Armed'
      : live.armed === 'disarmed'
        ? 'Disarmed'
        : 'Armed state unknown';

  const blocked = writeBlockedBy(live);
  const everWritten = snapshot.settings.some((setting) => setting.applied === true);

  const read = async (): Promise<void> => {
    setBusy(true);
    try {
      await board.lookup(name);
      await board.describe(name);
    } finally {
      setBusy(false);
    }
  };

  const save = async (): Promise<void> => {
    setBusy(true);
    try {
      await board.save();
    } finally {
      setBusy(false);
    }
  };

  return (
    <>
      <div className={`armed ${cls}`}>
        <div className="headline">
          <span>{word}</span>
          <span className="implication">
            {live.lastSeenMs === null
              ? 'no status frame has arrived yet'
              : `from a status frame ${Math.round(live.lastSeenMs / 1000)} s ago`}
          </span>
        </div>
        <p className="because">
          {blocked === null
            ? 'Read from the board’s own status frame, and this is what gates every write below. The board is the authority on whether it is armed; nothing typed into this page can change that answer.'
            : `Read from the board’s own status frame. Writes are refused while ${blocked}.`}
        </p>
      </div>

      <Panel
        title="What this is"
        note="read from the board, never assumed"
      >
        {identity === null ? (
          <p className="muted">the board did not describe itself</p>
        ) : (
          <dl className="kv">
            <Fact label="firmware">
              {identity.variant.known
                ? identity.variant.variant
                : `${identity.variant.variant} — a firmware this app has no name table for`}
            </Fact>
            <Fact label="release">{identity.release.version || '?'}</Fact>
            <Fact label="board">
              {identity.board === null
                ? '?'
                : `${identity.board.boardName} (${identity.board.targetName})`}
            </Fact>
            <Fact label="identifier">{identity.board?.boardIdentifier ?? '?'}</Fact>
            <Fact label="manufacturer">{identity.board?.manufacturer ?? '?'}</Fact>
            <Fact label="MSP">
              {identity.api.apiMajor}.{identity.api.apiMinor} — protocol version{' '}
              {identity.api.protocolVersion}
            </Fact>
          </dl>
        )}
      </Panel>

      <Panel title="Live" note="the reads this app is allowed to make">
        <dl className="kv">
          <Fact label="attitude">
            {live.attitude === null
              ? '?'
              : `${fmt(live.attitude.rollDeg, 1)}° roll, ${fmt(live.attitude.pitchDeg, 1)}° pitch, ${fmt(live.attitude.yawDeg, 1)}° yaw`}
          </Fact>
          <Fact label="battery">
            {live.analog === null
              ? '?'
              : `${fmt(live.analog.volts, 1)} V, ${live.analog.mahDrawn} mAh drawn`}
          </Fact>
          <Fact label="position">
            {live.gps === null || live.gps.fixType === 0
              ? 'no fix'
              : `${live.gps.satellites} satellites, ${live.gps.lat / 1e7}, ${live.gps.lon / 1e7}`}
          </Fact>
          <Fact label="sensors">
            {live.status === null
              ? '?'
              : Object.entries(live.status.sensors)
                  .filter(([, present]) => present)
                  .map(([sensor]) => sensor)
                  .join(', ') || 'none reported'}
          </Fact>
          <Fact label="loop">{live.status === null ? '?' : `${live.status.cycleTimeUs} µs`}</Fact>
          <Fact label="frames read">{snapshot.counts.frames}</Fact>
        </dl>
        <p className="muted small">? = not reported by this board.</p>
      </Panel>

      <Panel
        title="Settings"
        note="by name, because MSP has no request that lists them"
      >
        <div className="row">
          <input
            type="text"
            value={name}
            placeholder="failsafe_throttle"
            aria-label="setting name"
            onChange={(event) => setName(event.target.value)}
            onKeyDown={(event) => {
              if (event.key === 'Enter') void read();
            }}
          />
          <Button type="button" onClick={() => void read()} disabled={busy || name.trim() === ''}>
            {busy ? 'Reading…' : 'Read'}
          </Button>
        </div>
        {snapshot.settings.length === 0 ? (
          <p className="muted small">Nothing read yet. MSP has no parameter list — type a name to read it.</p>
        ) : (
          <HTMLTable compact striped className="data-table">
            <tbody>
              {snapshot.settings.map((setting) => (
                <SettingRow
                  key={setting.name}
                  setting={setting}
                  blocked={blocked}
                  busy={busy}
                  onWrite={async (value) => {
                    setBusy(true);
                    try {
                      await board.write(setting.name, value);
                    } finally {
                      setBusy(false);
                    }
                  }}
                />
              ))}
            </tbody>
          </HTMLTable>
        )}

        {/*
          Persisting, kept visibly separate from writing, because they are
          different acts with different consequences: a write changes the
          running configuration and is gone when the battery comes out, and the
          save is what makes it survive. The board refuses the save itself while
          armed, so this is the second of two gates rather than the only one.
        */}
        <div className="row">
          <Button
            type="button"
            intent={everWritten ? 'warning' : 'none'}
            disabled={busy || blocked !== null || !everWritten}
            onClick={() => void save()}
          >
            Save to flash
          </Button>
          <span className="muted small">
            {blocked !== null
              ? `Not offered while ${blocked}.`
              : everWritten
                ? 'Writes so far changed the running configuration only. This is the separate act that puts it in flash, and both firmwares refuse it while armed.'
                : 'Nothing has been written yet, so there is nothing to persist.'}
          </span>
        </div>
      </Panel>

      <Panel title="What this connection cannot do" note="stated, not implied">
        <ul className="list-plain">
          {FOREIGN_LIMITATIONS.map((line) => (
            <li key={line}>{line}</li>
          ))}
        </ul>
      </Panel>

      <Panel title="Trace" note="what happened, in order">
        <ol className="list-plain">
          {snapshot.events.map((event, index) => (
            <li key={`${event.atMs}-${index}`} className={event.level}>
              {event.text}
            </li>
          ))}
        </ol>
      </Panel>
    </>
  );
}

function Fact({ label, children }: { label: string; children: React.ReactNode }) {
  return (
    <>
      <dt>{label}</dt>
      <dd>{children}</dd>
    </>
  );
}

/**
 * One setting: what the board holds, how it describes itself, and a way to
 * change it.
 *
 * The draft value starts empty and the field is a *placeholder* showing what
 * the board holds, not a pre-filled value. That is the difference between a
 * person typing a number and a person pressing a button that resends the
 * number already there — and on a board whose ranges this app only knows
 * because the board said so, a button that looks like "confirm" and writes is
 * exactly the kind of control that gets pressed by accident.
 */
function SettingRow({
  setting,
  blocked,
  busy,
  onWrite,
}: {
  setting: ForeignSetting;
  blocked: string | null;
  busy: boolean;
  onWrite: (value: string) => Promise<void>;
}) {
  const [draft, setDraft] = useState('');
  const canWrite = blocked === null && !busy && draft.trim() !== '';

  return (
    <tr>
      <td className="name">{setting.name}</td>
      <td>
        {setting.refusal !== null ? (
          <span className="unknown">{setting.refusal}</span>
        ) : setting.value === '' || setting.value === null ? (
          <span className="unknown">the board did not give a value</span>
        ) : (
          setting.value
        )}
      </td>
      <td className="muted small">
        {setting.info === null
          ? ''
          : (['pgn', 'type', 'min', 'max', 'default'] as const)
              .filter((key) => setting.info?.fields[key] !== undefined)
              .map((key) => `${key}=${setting.info?.fields[key]}`)
              .join('  ')}
      </td>
      <td>
        <input
          type="text"
          value={draft}
          placeholder={setting.value ?? 'value'}
          aria-label={`new value for ${setting.name}`}
          onChange={(event) => setDraft(event.target.value)}
        />
        <Button
          type="button"
          disabled={!canWrite}
          title={blocked ?? undefined}
          onClick={() => void onWrite(draft)}
        >
          Write
        </Button>
      </td>
      <td className="muted small">
        {setting.applied === true ? (
          setting.before === null ? (
            // No read ever preceded this, so "it changed" is not a thing this
            // app can say — only "the board now reports this value".
            <span className="good">the board now reports {setting.value}</span>
          ) : (
            <span className="good">
              the board agreed: {setting.before} → {setting.value}
            </span>
          )
        ) : setting.applied === false ? (
          <span className="unknown">
            not applied — {setting.writeRefusal}
            {setting.before === null ? '' : `, and it still holds ${setting.before}`}
          </span>
        ) : null}
      </td>
    </tr>
  );
}
