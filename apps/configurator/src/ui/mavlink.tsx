import { Button, HTMLTable } from '@blueprintjs/core';
import { useCallback, useState, useSyncExternalStore } from 'react';

import {
  MAV_LIMITATIONS,
  type MavBoard,
  type MavParameter,
  type MavSnapshot,
  type MavWrite,
} from '../session/mavlink';
import { Panel, fmt } from './panels';

/**
 * A vehicle that is not ours.
 *
 * The third workspace, and the one where what is *missing* matters most. A
 * MAVLink vehicle will accept an arm command, a mode change and a mission
 * upload, and this page offers none of them — not as disabled buttons, which
 * would suggest they are one permission away, but as nothing at all. What is
 * left is mostly a page that watches: what the vehicle says it is, what it is
 * streaming, what it is doing, and what its parameter table contains.
 *
 * **It offered no write at all until milestone 13, and now it offers exactly
 * two** — a telemetry rate, and one named parameter. That is the same trade the
 * MSP page made, and the sentence that used to stand here ("this page offers
 * none of them", of a parameter write) is the record of what changed. The
 * difference from MSP is worth stating on the page as well as in the session:
 * the armed gate here is *this app's own rule*, not the vehicle's, because
 * neither ArduPilot 4.7.1 nor PX4 1.17.0 refuses a `PARAM_SET` while armed.
 *
 * The armed banner is the same three states as the other two pages, in the same
 * colours, for the same reason. A vehicle whose heartbeat stopped arriving 30
 * seconds ago is not a disarmed vehicle, and this page refuses to draw it as
 * one. That is also why the gate below is a function of `stale` and not only of
 * `armed`: the one place on this page where being wrong moves a number the
 * aircraft acts on is a parameter write.
 */

/**
 * Why a parameter write is refused right now, or null when it is not.
 *
 * Deliberately the same three answers as the MSP page's `writeBlockedBy`, in
 * the same order, because a person who has learned to read one of these pages
 * should not have to learn the other. What differs is only where the answer
 * comes from, and that is the point worth writing down: on MSP the board's own
 * status frame is an authority on whether it is armed, while here the heartbeat
 * is a *report* and the refusal is this app declining to send. The session
 * enforces the same three cases; this function exists so the button can say
 * which one is in the way before it is pressed.
 */
function writeBlockedBy(live: MavSnapshot['live']): string | null {
  if (live.armed === 'armed') return 'the vehicle is armed';
  if (live.stale || live.lastSeenMs === null) {
    return 'the armed state is stale, and stale is not disarmed';
  }
  if (live.armed !== 'disarmed') return 'the armed state is unknown';
  return null;
}

function useMav(board: MavBoard | null): MavSnapshot | null {
  const subscribe = useCallback(
    (listener: () => void) => (board === null ? () => {} : board.subscribe(listener)),
    [board],
  );
  const get = useCallback(() => (board === null ? null : board.snapshot), [board]);
  return useSyncExternalStore(subscribe, get, get);
}

/** Message ids this page offers to ask for at a higher rate, and why those. */
const RATES: ReadonlyArray<{ msgid: number; label: string }> = [
  { msgid: 30, label: 'Attitude' },
  { msgid: 33, label: 'Position' },
  { msgid: 74, label: 'Airspeed and heading' },
  { msgid: 65, label: 'RC channels' },
];

export function MavWorkspace({ board }: { board: MavBoard }) {
  const snapshot = useMav(board);
  const [busy, setBusy] = useState(false);
  const [hz, setHz] = useState(4);

  if (snapshot === null) return null;
  const { identity, live, firmware } = snapshot;

  const cls =
    live.armed === 'armed' ? 'is-armed' : live.armed === 'disarmed' ? 'is-disarmed' : 'is-unknown';
  const word =
    live.armed === 'armed'
      ? 'Armed'
      : live.armed === 'disarmed'
        ? 'Disarmed'
        : 'Armed state unknown';

  const blocked = writeBlockedBy(live);

  const read = async (): Promise<void> => {
    setBusy(true);
    try {
      await board.readParameters();
    } finally {
      setBusy(false);
    }
  };

  // The row's own `type` number is deliberately *not* passed down: the session
  // looks the type up from the value the vehicle itself reported, because a
  // write declaring a different type than the vehicle holds is a PX4 `param
  // types mismatch` and an ArduPilot no-op. Threading the row's copy through
  // here would put a second authority on the wire for no gain.
  const write = async (id: string, value: number): Promise<void> => {
    setBusy(true);
    try {
      await board.writeParameter(id, value);
    } finally {
      setBusy(false);
    }
  };

  const unread = snapshot.seen.filter((item) => item.name === null);

  return (
    <>
      <div className={`armed ${cls}`}>
        <div className="headline">
          {/* The space between these two spans is load-bearing, and it is here
              because its absence was invisible on screen and visible in every
              extraction of this page's text. Flex `gap` draws a gap; it does not
              put a character in the DOM, so `innerText` read the two spans
              together as "Armedfrom a heartbeat 2 s ago" — one glued word, and
              one that a `\bArmed\b` could not match. That is what made the
              browser check that asserts this transition fail while the banner
              was drawing the right thing. The gap is still what a person sees;
              this is what everything else sees. */}
          <span>{word}</span>{' '}
          <span className="implication">
            {live.lastSeenMs === null
              ? 'no heartbeat has arrived yet'
              : `from a heartbeat ${Math.round(live.lastSeenMs / 1000)} s ago`}
          </span>
        </div>
        <p className="because">
          {live.stale || live.lastSeenMs === null
            ? 'The heartbeat that carries this state has stopped arriving, so the vehicle’s present state is unknown. It is shown as unknown rather than as disarmed — the last thing it said is not the last thing that happened.'
            : 'Read from the heartbeat the vehicle sends on its own. This app has no way to arm or disarm it, which is why nothing here is gated on this state.'}
        </p>
      </div>

      <Panel title="What this is" note="from the vehicle’s own heartbeat, heard not asked for">
        {identity === null ? (
          <p className="muted">the vehicle has not announced itself</p>
        ) : (
          <dl className="kv">
            <Fact label="autopilot">{identity.autopilotName}</Fact>
            <Fact label="airframe">{identity.typeName}</Fact>
            <Fact label="system">
              {identity.systemId}.{identity.componentId}
            </Fact>
            <Fact label="MAVLink">
              v{identity.framing} on the wire — the `mavlink_version` field reads{' '}
              {identity.mavlinkVersion}, which is a protocol constant and not a fact about this link
            </Fact>
            <Fact label="mode">custom mode {identity.customMode}, base mode {identity.baseMode}</Fact>
            <Fact label="status">state {identity.systemStatus}</Fact>
            {firmware !== null && (
              <>
                <Fact label="flight stack">
                  {firmware.flightSwVersion || '?'} (middleware{' '}
                  {firmware.middlewareSwVersion || '?'}, OS {firmware.osSwVersion || '?'})
                </Fact>
                <Fact label="board">
                  vendor {firmware.vendorId}, product {firmware.productId}, board{' '}
                  {firmware.boardVersion || '?'}
                </Fact>
                <Fact label="uid">{firmware.uid || '?'}</Fact>
              </>
            )}
          </dl>
        )}
        {firmware === null && (
          <p className="muted small">The vehicle has not sent AUTOPILOT_VERSION.</p>
        )}
      </Panel>

      <Panel title="Live" note="the vehicle streams this; nothing above asked for it">
        <dl className="kv">
          <Fact label="attitude">
            {live.attitude === null
              ? '?'
              : `${fmt(live.attitude.rollDeg, 1)}° roll, ${fmt(live.attitude.pitchDeg, 1)}° pitch, ${fmt(live.attitude.yawDeg, 1)}° yaw`}
          </Fact>
          <Fact label="position">
            {live.position === null
              ? '?'
              : `${fmt(live.position.latDeg, 7)}, ${fmt(live.position.lonDeg, 7)} at ${fmt(live.position.altM, 1)} m`}
          </Fact>
          <Fact label="heading">
            {live.position === null || live.position.hdgDeg === null
              ? 'the vehicle did not say'
              : `${fmt(live.position.hdgDeg, 0)}°`}
          </Fact>
          <Fact label="velocity">
            {live.position === null
              ? '?'
              : `${fmt(live.position.vxCms / 100, 1)}, ${fmt(live.position.vyCms / 100, 1)}, ${fmt(live.position.vzCms / 100, 1)} m/s`}
          </Fact>
          <Fact label="airspeed">
            {live.vfrHud === null
              ? '?'
              : `${fmt(live.vfrHud.airspeedMs, 1)} m/s air, ${fmt(live.vfrHud.groundspeedMs, 1)} m/s ground, throttle ${fmt(live.vfrHud.throttlePct, 0)}%`}
          </Fact>
          <Fact label="battery">
            {live.sysStatus === null
              ? '?'
              : `${fmt(live.sysStatus.voltageV, 2)} V, ${fmt(live.sysStatus.currentA, 1)} A${
                  live.sysStatus.batteryRemainingPct === null
                    ? ', remaining not reported'
                    : `, ${live.sysStatus.batteryRemainingPct}% remaining`
                }`}
          </Fact>
          <Fact label="GPS">
            {live.gps === null
              ? '?'
              : `${live.gps.fixName}, ${live.gps.satellitesVisible} satellites`}
          </Fact>
          <Fact label="RC">
            {live.rc === null ? '?' : `${live.rc.chancount} channels, rssi ${live.rc.rssi}`}
          </Fact>
          <Fact label="servos">
            {live.servos === null
              ? '?'
              : live.servos.servos.slice(0, 8).map((value) => `${value}`).join('  ')}
          </Fact>
        </dl>
        <p className="muted small">? = not sent by the vehicle. A heading of 0xffff means no heading, not north.</p>
      </Panel>

      <Panel
        title="Parameters"
        note="read from the vehicle, never assumed"
        actions={
          <Button type="button" onClick={() => void read()} disabled={busy || snapshot.phase !== 'ready'}>
            {busy ? 'Reading…' : 'Read the table'}
          </Button>
        }
      >
        {snapshot.parameters.length === 0 ? (
          <p className="muted small">Nothing read yet.</p>
        ) : (
          <HTMLTable compact striped className="data-table">
            <tbody>
              {snapshot.parameters.map((parameter) => (
                <MavParameterRow
                  key={parameter.id}
                  parameter={parameter}
                  total={snapshot.parameters.length}
                  write={snapshot.writes.filter((item) => item.id === parameter.id).pop() ?? null}
                  blocked={blocked}
                  busy={busy}
                  onWrite={write}
                />
              ))}
            </tbody>
          </HTMLTable>
        )}
        <p className="muted small">
          No writes while armed or while the armed state is unknown. ArduPilot saves a parameter as
          it is set; a write counts once the vehicle echoes the value.
        </p>
      </Panel>

      <Panel
        title="Telemetry rates"
        note="a write to the vehicle, and one of the two this page offers"
      >
        <div className="row">
          <label className="small muted">
            rate
            <input
              type="number"
              min={1}
              max={50}
              value={hz}
              aria-label="stream rate in hertz"
              onChange={(event) => setHz(Number(event.target.value))}
              style={{ width: 70, marginLeft: 8 }}
            />
            Hz
          </label>
          {RATES.map((rate) => (
            <Button
              key={rate.msgid}
              type="button"
              minimal
              disabled={snapshot.phase !== 'ready'}
              onClick={() => board.requestStream(rate.msgid, hz)}
            >
              {rate.label} at {hz} Hz
            </Button>
          ))}
        </div>
        <p className="muted small">
          Changes only how often the vehicle reports. Rate 0 is refused.
        </p>
        {snapshot.acks.length > 0 && (
          <HTMLTable compact striped className="data-table">
            <tbody>
              {snapshot.acks.map((ack, index) => (
                <tr key={`${ack.command}-${index}`}>
                  <td className="name">command {ack.command}</td>
                  <td>{ack.resultName}</td>
                  <td className="muted small">progress {ack.progress}%</td>
                </tr>
              ))}
            </tbody>
          </HTMLTable>
        )}
      </Panel>

      <Panel title="What the vehicle is saying" note="counted, including what this app cannot read">
        {snapshot.seen.length === 0 ? (
          <p className="muted">nothing heard yet</p>
        ) : (
          <HTMLTable compact striped className="data-table">
            <tbody>
              {snapshot.seen.map((item) => (
                <tr key={item.msgid}>
                  <td className="name">{item.name ?? `message ${item.msgid}`}</td>
                  <td>{item.count}</td>
                  <td className="muted small">
                    {item.name === null ? (
                      <span className="unknown">
                        no definition in this app — its checksum cannot be checked, so it is never
                        parsed
                      </span>
                    ) : (
                      ''
                    )}
                  </td>
                </tr>
              ))}
            </tbody>
          </HTMLTable>
        )}
        <p className="muted small">
          {unread.length === 0
            ? `${snapshot.counts.frames} frames read, ${snapshot.counts.issues} refused.`
            : `${unread.length} message type(s) have no definition here and are counted, not decoded.`}
          {snapshot.counts.signed > 0 && ` ${snapshot.counts.signed} frames were signed.`}
        </p>
      </Panel>

      <Panel title="What this connection cannot do" note="stated, not implied">
        <ul className="list-plain">
          {MAV_LIMITATIONS.map((line) => (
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

/**
 * One parameter, and the one control on this page that changes the vehicle.
 *
 * The outcome cell is the four-fact discipline in a single column, and it is
 * written so that "pending" cannot be mistaken for "done": a sent-but-unanswered
 * write says so, and an answered-with-something-else write names both numbers
 * rather than reporting a failure without saying what the vehicle actually
 * holds. `disagreed` is the path a genuinely read-only ArduPilot parameter takes
 * — the write is accepted by the link, refused by the parameter, and the
 * vehicle answers with its old value — which is exactly the case a page that
 * only showed "sent" would lose.
 */
function MavParameterRow({
  parameter,
  total,
  write,
  blocked,
  busy,
  onWrite,
}: {
  parameter: MavParameter;
  total: number;
  write: MavWrite | null;
  blocked: string | null;
  busy: boolean;
  onWrite: (id: string, value: number) => Promise<void>;
}) {
  const [draft, setDraft] = useState('');
  const parsed = Number(draft.trim());
  const canWrite =
    blocked === null && !busy && draft.trim() !== '' && Number.isFinite(parsed);

  return (
    <tr>
      <td className="name">{parameter.id}</td>
      <td>{fmt(parameter.value, 6)}</td>
      <td className="muted small">
        index {parameter.index} of {total}, type {parameter.type}
      </td>
      <td>
        <input
          type="text"
          value={draft}
          placeholder={fmt(parameter.value, 6)}
          aria-label={`new value for ${parameter.id}`}
          onChange={(event) => setDraft(event.target.value)}
        />
        <Button
          type="button"
          disabled={!canWrite}
          title={blocked ?? undefined}
          onClick={() => void onWrite(parameter.id, parsed)}
        >
          Write
        </Button>
      </td>
      <td className="muted small">
        {write === null ? null : write.outcome === 'pending' ? (
          <span className="unknown">sent, and the vehicle has not answered yet</span>
        ) : write.outcome === 'agreed' ? (
          <span className="good">the vehicle agreed: {fmt(write.value, 6)}</span>
        ) : write.outcome === 'disagreed' ? (
          // Not an error and not a success: the vehicle took the frame and kept
          // its own value, which on ArduPilot is what a read-only parameter does.
          <span className="unknown">
            the vehicle kept its own value — {write.detail}
          </span>
        ) : (
          <span className="unknown">not sent — {write.detail}</span>
        )}
      </td>
    </tr>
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
