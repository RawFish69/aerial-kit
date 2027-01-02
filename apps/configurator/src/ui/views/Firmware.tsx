import type { SessionSnapshot } from '../../session/types';
import type { TransportInfo } from '../../transport/types';
import { featureNames } from '../../protocol/features';
import { IdentityPanel, Notice, Panel } from '../panels';

/**
 * What this board is running, and the one thing this app will not do about it.
 *
 * **A reading, no action** for the flight controller. There is no file picker here, no progress bar and no
 * button that writes flash — not because the panel is unfinished but because
 * flashing from a window is refused on the record, and a refusal that renders as
 * a disabled button invites a person to look for the way to enable it:
 *
 *   > Writing flash from a window is the one operation that can leave an
 *   > aircraft unable to say what happened to it, and it is not a thing to make
 *   > easy.
 *
 * `firmware/docs/27-configurator.md:42` — and the radio module
 * page's flasher is a different part and not covered by it.
 *
 * ## What the wire carries, and what only the console can say
 *
 * This panel is also where the gap between the two is written down, because a
 * person who wants to know which firmware they are talking to will look here
 * first and should not have to guess why there is no revision on the page.
 *
 * `hello` carries a product string, a protocol version, the parameter count, the
 * changed-since-saved count and a configuration hash. It does **not** carry a
 * revision or a build stamp: the console's `version` prints those from
 * `AK_REV_STR` and `AK_STAMP_STR` (`firmware/src/core/ak_cli.c:746-747`), which
 * are compile-time strings in the image and never cross this wire. Fetching them
 * would need a console passthrough, which is refused for the reason recorded in
 * `firmware/docs/16-protocol.md` — the protocol has no authentication of its
 * own, so a passthrough is a remote shell on an unauthenticated socket that also
 * carries the aircraft's secrets.
 *
 * So the honest rendering of "which firmware is this" is *two* facts, side by
 * side: what the board said here, and the sentence saying the rest is on the
 * console and out of this app's reach.
 */
export function FirmwareView({
  snapshot,
  transport,
  nowMs,
}: {
  snapshot: SessionSnapshot;
  transport: TransportInfo;
  nowMs: number;
}) {
  const identity = snapshot.identity;
  const features = identity?.features ?? null;

  return (
    <div className="stack" style={{ marginTop: 0 }}>
      {/* The same panel Identity draws, not a second copy of it. A board's
          identity rendered two ways is two answers that agree until one of them
          is edited, and the tab is here for the refusal below, not for a
          differently-worded header. */}
      <IdentityPanel
        identity={identity}
        transport={transport}
        phase={snapshot.phase}
        openedAtMs={snapshot.openedAtMs}
        nowMs={nowMs}
      />

      <Panel title="What this firmware answers" note={features === null ? 'no capability word' : `${featureNames(features).length} claimed`}>
        {identity === null ? (
          <p className="muted">Nothing has answered `hello`, so there is nothing to report.</p>
        ) : features === null ? (
          <p className="muted">This firmware does not say which optional commands it has; each tab asks and reports the answer.</p>
        ) : (
          <>
            <p className="muted small">Optional commands this board says it answers.</p>
            <div className="chips">
              {featureNames(features).map((name) => (
                <code key={name} className="chip">
                  {name}
                </code>
              ))}
              {featureNames(features).length === 0 && (
                <span className="muted">
                  None. The board sent a capability word with no bits set, which is its answer and
                  not a missing reply.
                </span>
              )}
            </div>
          </>
        )}
      </Panel>

      <Panel title="Flashing">
        <Notice intent="warning">
          This tab does not flash the flight controller. On STM32 and AT32 boards, disarm and run{' '}
          <code>dfu</code> on the console, then <code>dfu-util</code> (on ESP32 devkits, flash with{' '}
          <code>idf.py</code>); the link drops while it runs. Flash firmware in the top bar flashes
          Rev A3 radios only.
        </Notice>
      </Panel>

      <Panel title="Not reported over this link">
        <p className="small muted">
          Firmware revision and build date are not sent over this link: run <code>version</code> on
          the console.
        </p>
      </Panel>
    </div>
  );
}
