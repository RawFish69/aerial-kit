import { reasonFor, Feature } from '../../protocol/features';
import { groupHeading } from '../../protocol/constants';
import type { SessionSnapshot } from '../../session/types';
import { ParametersPanel, type ParameterActions } from '../panels';

/**
 * One group of the parameter table, drawn as a tab of its own.
 *
 * **These tabs are the same rows `Parameters` draws, narrowed by the board's own
 * group byte** — not a second table, not a curated list, and not a set of
 * controls invented for the occasion. That is the whole design: a person who
 * changes `rate_kp_roll` here and then opens Parameters sees one row changed,
 * because there is one row. Any other arrangement would be two screens that
 * agree until the day they do not.
 *
 * The narrowing is by *number*, taken from the wire's `param info` page. This
 * app carries its own copy of the names (`PARAM_GROUPS`) because the wire sends
 * the byte and nothing else, and a number it cannot name renders as unknown
 * rather than as a neighbour's heading.
 *
 * **A tab whose group is empty on this board says so, and that is not the same
 * answer as a tab that has not read the table.** A board with no `power`
 * parameters and a board whose metadata has not arrived both draw no rows; only
 * one of them is a fact about the aircraft, and the panel is written so it can
 * never confuse the two.
 */
export function GroupView({
  snapshot,
  actions,
  busy,
  group,
  blurb,
}: {
  snapshot: SessionSnapshot;
  actions: ParameterActions;
  busy: boolean;
  /** `ak_param_group_t`, as the board sent it. */
  group: number;
  /**
   * What this group is for and where it lands in the firmware. See `BLURBS`.
   *
   * Nullable, and null draws no paragraph rather than an empty one — a group
   * this app has no grounded prose for says nothing, which is the only honest
   * option. A test holds the map and the tab list together so this does not
   * happen by accident, but the component does not have to pretend it cannot.
   */
  blurb: string | null;
}) {
  const rows = snapshot.parameters;
  const described = rows.filter((row) => row.meta !== null);
  const mine = rows.filter((row) => row.meta?.group === group);
  const heading = groupHeading(group) ?? `Group ${group}`;

  return (
    <div className="stack" style={{ marginTop: 0 }}>
      {blurb !== null && <p className="bp5-text-muted small" style={{ margin: 0 }}>{blurb}</p>}

      {rows.length === 0 ? (
        <p className="muted">Parameters have not been read yet. Open Parameters first.</p>
      ) : described.length === 0 ? (
        // Every row with no metadata at all. This happens on a firmware that
        // answers `param get` and not `param info`, and the honest sentence is
        // about the *metadata*, not about this group: this app cannot say which
        // rows are in `{heading}` because nothing told it what the groups are.
        <p className="muted">This firmware does not say which parameters belong to {heading}. They are all under <strong>Parameters</strong>.</p>
      ) : mine.length === 0 ? (
        <p className="muted">This board has no <strong>{heading.toLowerCase()}</strong> parameters.</p>
      ) : (
        <>
          <p className="small muted" style={{ margin: 0 }}>
            {mine.length} of {rows.length} parameters. Editing works as in Parameters.
          </p>
          <ParametersPanel
            rows={mine}
            allRows={rows}
            permission={snapshot.permission}
            unsaved={snapshot.unsaved}
            busy={busy}
            resetReason={reasonFor(snapshot.identity?.features ?? null, Feature.PARAM_DEFAULT, 'param default')}
            actions={actions}
          />
        </>
      )}
    </div>
  );
}

/**
 * What each group is for, and where it lands in the firmware.
 *
 * Keyed by `ak_param_group_t`'s numbers, and **every sentence names the code it
 * is about** — with the line number, so a reader can go and read the thing it
 * names rather than taking the paragraph's word for it.
 *
 * **The keys are exactly the groups this app draws a tab for**, and a test
 * holds the two together. A paragraph for a group with no tab would be prose
 * nothing renders, and the way that goes wrong is not that it rots — it is that
 * it looks like the tab exists.
 *
 * Every claim here is against this tree's own source, read rather than
 * remembered. The first draft of this map was not: it said the F405 registers
 * no `power` parameters at all. It registers five. `param info` over the wire,
 * against `build-host/aerialkit-fw-sim`, returns 92 entries and only groups 0
 * (`none`) and 11 (`network`) are empty — so the paragraph below is about five
 * real rows a person can edit, not about a group that is not there.
 */
export const BLURBS: Record<number, string> = {
  1: 'Rate loop gains, gyro and D-term filters, and the full-stick rotation rate.',
  2: 'Self-levelling: how hard it levels and how far it may lean.',
  3: 'What must be true before the aircraft will arm.',
  5: 'Which airframe mix flies. Changing it moves the motor and servo outputs.',
  7: 'Battery measurement, warning levels and return on low battery.',
  8: 'What happens when the link drops, and the geofence.',
};
