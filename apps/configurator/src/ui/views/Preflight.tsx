import { Button } from '@blueprintjs/core';
import {
  PREFLIGHT_MARKERS,
  PREFLIGHT_VERDICT_NAMES,
  PreflightVerdict,
} from '../../protocol/constants';
import type { PreflightLineView, PreflightView as PreflightState } from '../../session/types';
import { formatDuration, Notice, Panel } from '../panels';

/**
 * The board's own preflight checklist.
 *
 * **The sentences are the firmware's, character for character.** `detail` is
 * not a summary this app wrote about a number the board sent — it is the line
 * the board's console prints, `name` and reading and all, and the best thing
 * this panel can do with it is set it in the same monospace column and stay out
 * of the way. Rebuilding it from parts would be a second author of the
 * firmware's prose, and the two would agree right up until one of them was
 * edited. `tools/akproto_firmware_check.py` compares the console's output with
 * what the wire carries for exactly this reason.
 *
 * **Nothing here polls**, and that is a decision about what a checklist *is*.
 * The lines are a reading of the state the board was in when it built them, and
 * a board rebuilt the same way a second later would print the same sentences
 * with different counters in them — `tick advanced after 11881 spins` becomes
 * `11882`. Redrawing that once a second would be a page of numbers changing
 * under a person's eyes while the words stayed still, which invites reading the
 * movement as the thing being checked. A read is asked for once, and asked for
 * again on a click.
 *
 * ## The three verdicts, and why a page cannot collapse them
 *
 *  - **FAIL** is the firmware being wrong about itself: a console on a pin the
 *    board does not have, no crystal, a dead tick, a damaged configuration
 *    sector. These are the ones to act on, and they are counted at the top.
 *  - **ok** is a check that ran and was happy.
 *  - **reading** — `--` on the console — is a fact rather than a verdict: no
 *    IMU fitted, no GPS messages, a blackbox with three records in it. A board
 *    with no sensor on it is a board with no sensor, and drawing that as a fault
 *    is how people learn to ignore the whole column. It is also not a pass: an
 *    aircraft with no receiver has not been checked, it has been measured.
 *
 * So the panel counts the three separately and never adds them up. "24 checks
 * passed" is a sentence this page is not entitled to write about a board that
 * reported nine passes and fifteen readings.
 *
 * ## What the tab does on a board that does not answer
 *
 * It opens, and says so where the list would be. That is the Receiver's and the
 * Sensors' rule rather than a rail that goes grey: `preflight` is a `0x12`
 * opcode behind a capability bit, and a firmware that predates the bit answers
 * `0x7F`, which is a fact about *that build* — the useful sentence names the
 * opcode, and the rail could not produce it without guessing on the board's
 * behalf.
 */
export function PreflightView({
  preflight,
  nowMs,
  busy,
  reason,
  onRead,
}: {
  preflight: PreflightState;
  nowMs: number;
  busy: boolean;
  /** Why this board cannot be asked, or `null` when it can. From `reasonFor`,
   *  so the sentence is the same one the rail and every other panel uses. */
  reason: string | null;
  onRead: () => void;
}) {
  const lines = preflight.lines ?? [];
  const age = preflight.atMs === null ? null : Math.max(0, nowMs - preflight.atMs);
  const fails = lines.filter((line) => line.verdict === PreflightVerdict.FAIL).length;
  const passes = lines.filter((line) => line.verdict === PreflightVerdict.PASS).length;
  const readings = lines.length - fails - passes;

  return (
    <Panel
      title="Preflight"
      note={noteFor(preflight, fails, age)}
      actions={
        <Button minimal icon="refresh" onClick={onRead} disabled={busy || reason !== null}>
          Read it again
        </Button>
      }
    >
      {reason !== null ? (
        <>
          <Notice intent="warning">
            <p style={{ margin: 0 }}>{reason}.</p>
          </Notice>
          <p className="muted small">Same checklist as <code>preflight</code> on the console.</p>
        </>
      ) : preflight.error !== null ? (
        <>
          <Notice intent="danger" style={{ marginBottom: 12 }}>
            {preflight.error}
          </Notice>
          {/* Whatever came back before the failure stays. Half a checklist with
              the error over it is more use than an empty panel, and the board
              has already given it. */}
          <LineList lines={lines} />
        </>
      ) : lines.length === 0 ? (
        <p className="muted">
          {preflight.atMs === null
            ? 'Nothing read yet. The board has not been asked for its checklist.'
            : 'The board answered that it has no checklist. That is an answer rather than a silence — it is what a build with the checks compiled out says.'}
        </p>
      ) : (
        <>
          <div className="preflight-counts">
            <VerdictCount verdict={PreflightVerdict.FAIL} count={fails} />
            <VerdictCount verdict={PreflightVerdict.PASS} count={passes} />
            <VerdictCount verdict={PreflightVerdict.FACT} count={readings} />
            <span className="small muted">
              {lines.length} line{lines.length === 1 ? '' : 's'}
              {preflight.declared !== null && preflight.declared !== lines.length
                ? ` — the board said ${preflight.declared} when it was asked`
                : ''}
            </span>
          </div>

          {/* The count the board stated and the count that came back are two
              numbers, and a walk that read a shorter list than it was promised
              has a real explanation (the board rebuilt between pages) that is
              worth naming rather than hiding behind the smaller one. */}
          {preflight.declared !== null && preflight.declared !== lines.length && (
            <Notice intent="warning" style={{ marginBottom: 12 }}>
              The board said its checklist had {preflight.declared} lines and this walk assembled{' '}
              {lines.length}. The record is rebuilt each time it is asked for the first line, so the
              two numbers were read from two different moments.
            </Notice>
          )}

          <LineList lines={lines} />

          <p className="muted small"><strong>A reading, not a test:</strong> nothing here arms, spins a motor or writes.</p>
        </>
      )}
    </Panel>
  );
}

function noteFor(preflight: PreflightState, fails: number, age: number | null): string {
  if (preflight.reading) return 'asking the board';
  if (preflight.atMs === null) return 'not read';
  const when = `${formatDuration(age ?? 0)} ago`;
  if (fails === 0) return `no failures, read ${when}`;
  return `${fails} to act on, read ${when}`;
}

function VerdictCount({ verdict, count }: { verdict: PreflightVerdict; count: number }) {
  return (
    <span className={`preflight-count verdict-${verdict}${count === 0 ? ' is-zero' : ''}`}>
      <code className="mono">{PREFLIGHT_MARKERS[verdict]}</code>
      {count} {PREFLIGHT_VERDICT_NAMES[verdict]}
    </span>
  );
}

/** The checklist itself, one line per check, in the board's own order.
 *
 * Keyed by `index` rather than by name: a name could repeat in principle and an
 * index is what a reader asked for the line by, so a list that reordered between
 * two reads would redraw the lines that moved rather than matching them up by
 * text. */
function LineList({ lines }: { lines: readonly PreflightLineView[] }) {
  if (lines.length === 0) return null;
  return (
    <ul className="preflight-lines">
      {lines.map((line) => (
        <li key={line.index} className={`verdict-${line.verdict}`} title={line.name}>
          <code className="mono marker">{PREFLIGHT_MARKERS[line.verdict]}</code>
          <span className="sentence">{line.detail}</span>
        </li>
      ))}
    </ul>
  );
}
