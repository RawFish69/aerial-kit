import { Button } from '@blueprintjs/core';
import { useState } from 'react';
import {
  MISSION_STATUS_TEXT,
  MissionStatus,
  MissionVerb,
} from '../../protocol/constants';
import { waypointSlots, type WaypointSlot } from '../../protocol/mission';
import type { MissionState as MissionReply, Status } from '../../protocol/messages';
import type { MissionView as MissionState, ParameterRow } from '../../session/types';
import { formatDuration, Notice, Panel } from '../panels';

/**
 * The mission: what the aircraft is asked to fly, and what it is doing about it.
 *
 * ## The two facts, which is the whole of this panel
 *
 * **`requested` and `active` are different** and the wire carries them
 * separately for exactly this reason. `requested` is "the pilot or this app has
 * asked for a mission"; `active` is "the navigator is flying one". A board can
 * be requested and not active — the request is standing, the flight loop has not
 * taken it up, or the aircraft is disarmed and will not — and it can be active
 * when nothing here asked, because a switch or the console did. A panel that
 * collapsed the two into one word would be wrong about one of those cases every
 * time, and the way it would be wrong is by telling somebody a mission is
 * running when the aircraft is sitting on a bench.
 *
 * So they are drawn as two labelled facts, side by side, and neither is derived
 * from the other.
 *
 * ## Why `START` is two presses and `STOP` is one
 *
 * Starting is the nearest thing on this wire to an irreversible act: the
 * aircraft leaves for the first waypoint, and nothing this app can send brings
 * it back to where it was. It gets a confirmation. **Stopping does not**, and
 * that asymmetry is deliberate — a stop is the thing a person reaches for when
 * they are unsure, and a stop behind a confirmation dialog is a stop that
 * arrives a second late. The firmware makes the same distinction: `stop` is
 * answered whatever the state, before it checks anything else.
 *
 * ## Waypoints are parameters, and this panel says so
 *
 * There is no `add` verb and no waypoint editor here. `wp0_lat`, `wp0_lon`, …
 * live in the board's parameter table — they are range-checked by the table,
 * they appear in a backup, and `save` keeps them. This panel *plots* them; the
 * Parameters tab is where they are typed. Naming that is the difference between
 * a person finding the editor and a person concluding there isn't one.
 *
 * ## The plot has no tiles, and that is a decision
 *
 * Drawing the waypoints on a map would mean fetching tiles from a server, and
 * this app makes no network requests: it is a page that talks to one board. A
 * plain lat/lon frame with the slots and the aircraft's own position on it says
 * everything the numbers say and asks nobody for anything.
 */
export function MissionView({
  mission,
  parameters,
  status,
  nowMs,
  busy,
  reason,
  onRead,
  onMission,
}: {
  mission: MissionState;
  parameters: readonly ParameterRow[];
  /** The aircraft's last reported position, or `null` before a status frame. */
  status: Status | null;
  nowMs: number;
  busy: boolean;
  /** Why this board cannot be asked, or `null` when it can. From `reasonFor`,
   *  so the sentence is the one the rail and every other panel use. */
  reason: string | null;
  onRead: () => void;
  onMission: (verb: MissionVerb) => void;
}) {
  // The confirmation is not a dialog: it is the button changing what it says
  // and doing nothing else until it says the other thing. A modal for a verb on
  // a page like this is a second window to dismiss, and the second press is the
  // whole of what is needed.
  const [confirming, setConfirming] = useState(false);

  const state = mission.state;
  const age = mission.atMs === null ? null : Math.max(0, nowMs - mission.atMs);
  const slots = waypointSlots(parameters);
  const disabled = busy || reason !== null;

  const send = (verb: MissionVerb) => {
    setConfirming(false);
    onMission(verb);
  };

  return (
    <Panel
      title="Mission"
      note={noteFor(mission, age)}
      actions={
        <Button
          minimal
          icon="refresh"
          onClick={() => {
            setConfirming(false);
            onRead();
          }}
          disabled={disabled}
        >
          Read it again
        </Button>
      }
    >
      {reason !== null ? (
        <>
          <Notice intent="warning">
            <p style={{ margin: 0 }}>{reason}.</p>
          </Notice>
          <p className="muted small">Same as <code>mission start</code> and <code>mission stop</code> on the console.</p>
        </>
      ) : state === null ? (
        <p className="muted">
          {mission.error !== null
            ? `Nothing was read: ${mission.error}`
            : 'Nothing read yet. The board has not been asked about its mission.'}
        </p>
      ) : (
        <>
          {mission.error !== null && (
            <Notice intent="danger" role="alert" style={{ marginBottom: 12 }}>
              {mission.error}
            </Notice>
          )}

          <div className="mission-facts">
            <Fact
              label="requested"
              on={state.requested}
              yes="a mission is asked for"
              no="no mission is asked for"
            />
            <Fact
              label="flying"
              on={state.active}
              yes="the navigator is flying it"
              no="the navigator is not flying anything"
            />
          </div>

          {/* The board's own status sentence, and it is a sentence rather than a
              number on purpose: `NO_WAYPOINTS` and `NO_FIX` are the answers a
              person presses a button to get, and they say what to do next. */}
          {state.status !== MissionStatus.OK && (
            <Notice intent="warning" style={{ marginBottom: 12 }}>
              {MISSION_STATUS_TEXT[state.status]}
              {state.verb === null ? ' — the request named no verb this build has.' : '.'}
            </Notice>
          )}

          <dl className="mission-grid">
            <Row label="waypoints">
              {state.count === 0
                ? 'none — there is nothing to fly'
                : `${state.count}${state.count === 255 ? ' or more' : ''}`}
            </Row>
            <Row label="flying waypoint">
              {state.index === null ? 'none in progress' : `slot ${state.index + 1}`}
            </Row>
            <Row label="switch channel">
              {state.channel === null ? 'none configured' : `channel ${state.channel}`}
            </Row>
            <Row label="waypoints reached">{state.reached}</Row>
            <Row label="missions started">{state.started}</Row>
            <Row label="missions cancelled">{state.cancelled}</Row>
            <Row label="holding altitude">
              {state.active ? `${(state.holdAltMm / 1000).toFixed(1)} m` : 'nothing is being held'}
            </Row>
          </dl>

          <div className="row" style={{ gap: 8, flexWrap: 'wrap', marginBottom: 12 }}>
            {confirming ? (
              <>
                <Button
                  intent="danger"
                  icon="send-to"
                  disabled={disabled}
                  onClick={() => send(MissionVerb.START)}
                >
                  Confirm: start the mission
                </Button>
                <Button minimal onClick={() => setConfirming(false)}>
                  Cancel
                </Button>
              </>
            ) : (
              <Button
                icon="play"
                disabled={disabled}
                onClick={() => setConfirming(true)}
                title="The aircraft will leave for the first waypoint."
              >
                Start
              </Button>
            )}
            {/* One press, whatever the state. This is the button a person
                reaches for when they are unsure, and it must not be behind
                anything. */}
            {/* And never disabled by a request in flight: only by a board that
                cannot be asked at all. The session sends STOP even while
                another mission verb is being answered. */}
            <Button icon="stop" disabled={reason !== null} onClick={() => send(MissionVerb.STOP)}>
              Stop
            </Button>
            <Button
              icon="home"
              disabled={disabled}
              onClick={() => send(MissionVerb.HOME_SET)}
              title="Takes the aircraft's current position as home."
            >
              Set home
            </Button>
            <Button icon="cross" disabled={disabled} onClick={() => send(MissionVerb.HOME_CLEAR)}>
              Clear home
            </Button>
          </div>

          <WaypointPlot slots={slots} status={status} state={state} />

          <p className="muted small">These are <em>requests</em>; the state above is what the board did. Edit waypoints (<code>wp0_lat</code>, <code>wp0_lon</code>, …) on the Parameters tab.</p>
        </>
      )}
    </Panel>
  );
}

function noteFor(mission: MissionState, age: number | null): string {
  if (mission.reading) return 'asking the board';
  if (mission.atMs === null) return 'not read';
  const when = `${formatDuration(age ?? 0)} ago`;
  const state = mission.state;
  if (state === null) return `read ${when}`;
  if (state.active) return `flying waypoint ${(state.index ?? 0) + 1}, read ${when}`;
  if (state.requested) return `requested, not flying, read ${when}`;
  return `idle, read ${when}`;
}

/** One of the two facts, drawn as a labelled on/off rather than as a word the
 *  reader has to interpret. The two never add up to anything, which is why they
 *  are two elements and not a status line. */
function Fact({
  label,
  on,
  yes,
  no,
}: {
  label: string;
  on: boolean;
  yes: string;
  no: string;
}) {
  return (
    <div className={`mission-fact ${on ? 'on' : 'off'}`}>
      <span className="fact-label">{label}</span>
      <span className="fact-text">{on ? yes : no}</span>
    </div>
  );
}

function Row({ label, children }: { label: string; children: React.ReactNode }) {
  return (
    <>
      <dt>{label}</dt>
      <dd>{children}</dd>
    </>
  );
}

/**
 * The waypoints and the aircraft, on a plain lat/lon frame.
 *
 * **Scaled by `cos(latitude)` for longitude, and the frame says so.** A degree
 * of longitude is a degree of latitude times the cosine of the latitude, so a
 * plot that drew them at the same scale would stretch every mission
 * east-to-west by a factor of about 1.6 at 51°N — and the shape would look
 * plausible the whole time. The correction is one line and the label under the
 * frame names it, because an unexplained projection is a drawing somebody will
 * eventually measure off.
 *
 * **Slots with no position are not drawn at zero.** `waypointSlots` gives
 * `null` for a value this app cannot read, and a `null` that became 0 would put
 * a waypoint in the Gulf of Guinea; the frame lists them as unplottable
 * instead.
 */
function WaypointPlot({
  slots,
  status,
  state,
}: {
  slots: readonly WaypointSlot[];
  status: Status | null;
  state: MissionReply;
}) {
  const points = slots
    .map((slot) => ({ slot, lat: slot.lat, lon: slot.lon }))
    .filter((p): p is { slot: WaypointSlot; lat: number; lon: number } =>
      p.lat !== null && p.lon !== null,
    );

  const own =
    status === null || (status.lat === 0 && status.lon === 0)
      ? null
      : { lat: status.lat, lon: status.lon };

  if (points.length === 0 && own === null) {
    return (
      <p className="muted small">Nothing to plot: no waypoints and no position.</p>
    );
  }

  const lats = [...points.map((p) => p.lat), ...(own === null ? [] : [own.lat])];
  const lons = [...points.map((p) => p.lon), ...(own === null ? [] : [own.lon])];
  const midLat = (Math.min(...lats) + Math.max(...lats)) / 2;
  const kx = Math.cos((midLat * Math.PI) / 180);

  // A frame that is at least a little wide, so a mission of one waypoint and an
  // aircraft sitting on it is a dot in the middle rather than a division by
  // zero. The margin is a tenth of the span on each side.
  const spanLat = Math.max(Math.max(...lats) - Math.min(...lats), 1e-4);
  const spanLon = Math.max(Math.max(...lons) - Math.min(...lons), 1e-4);
  const minLat = Math.min(...lats) - spanLat / 10;
  const maxLat = Math.max(...lats) + spanLat / 10;
  const minLon = Math.min(...lons) - spanLon / 10;
  const maxLon = Math.max(...lons) + spanLon / 10;

  const W = 420;
  const H = 300;

  // One scale for both axes, so a mission that is square in the world is square
  // on the frame. Longitude is converted to degrees-of-latitude-equivalent
  // before the fit, which is what makes the two comparable; the frame is then
  // centred in the box rather than stretched to fill it.
  const dLat = maxLat - minLat;
  const dLon = (maxLon - minLon) * kx;
  const scale = Math.min(W / dLon, H / dLat);
  const offX = (W - dLon * scale) / 2;
  const offY = (H - dLat * scale) / 2;
  const x = (lon: number) => offX + (lon - minLon) * kx * scale;
  const y = (lat: number) => offY + (maxLat - lat) * scale;

  const unplottable = slots.filter((slot) => slot.incomplete || slot.lat === null || slot.lon === null);

  return (
    <>
      <svg
        className="mission-plot"
        viewBox={`0 0 ${W} ${H}`}
        role="img"
        aria-label="The mission's waypoints and the aircraft's position, on a latitude and longitude frame."
      >
        <rect x="0" y="0" width={W} height={H} className="plot-frame" />
        {points.map(({ slot, lat, lon }) => {
          const flying = state.active && state.index === slot.index;
          return (
            <g key={slot.index} transform={`translate(${x(lon)} ${y(lat)})`}>
              <circle r={flying ? 8 : 5} className={flying ? 'wp flying' : 'wp'} />
              <text className={flying ? 'wp-label flying' : 'wp-label'} y={-11} textAnchor="middle">
                {slot.index + 1}
              </text>
            </g>
          );
        })}
        {own !== null && (
          <g transform={`translate(${x(own.lon)} ${y(own.lat)})`} className="own">
            <circle r={4} />
            <text className="wp-label" y={16} textAnchor="middle">
              aircraft
            </text>
          </g>
        )}
      </svg>
      <p className="small muted" style={{ marginTop: 6 }}>
        North is up. No map tiles.
        {unplottable.length > 0 && (
          <>
            {' '}
            {unplottable.length} slot{unplottable.length === 1 ? '' : 's'} in the table{' '}
            {unplottable.length === 1 ? 'has' : 'have'} no position this app can read and{' '}
            {unplottable.length === 1 ? 'is' : 'are'} not drawn: {unplottable.map((s) => s.index + 1).join(', ')}.
          </>
        )}
        {state.count > slots.length && (
          <>
            {' '}
            The board says it has {state.count} waypoints and its table carries {slots.length} — the
            difference is rows this app could not read, or a count the board derived another way.
          </>
        )}
      </p>
    </>
  );
}
