import { Button } from '@blueprintjs/core';
import { useRef, useState } from 'react';
import type { SessionSnapshot } from '../../session/types';
import { Notice, Panel, type ParameterActions } from '../panels';

/**
 * The parameter table as a file the firmware itself can read.
 *
 * **The format is the firmware's, never a new one.** One `name`, an equals sign,
 * one value, one line — what `ak_params_serialize` writes (`ak_params.c:437`)
 * and what `ak_params_deserialize` reads back (`ak_params.c:514`). This app had
 * its own JSON format for exactly this job and it is gone, deliberately: a
 * backup only this app can open is not a backup, it is a hostage. A file written
 * here can be pasted at the console, written into the config sector, or read by
 * a build of the firmware that is years newer than this page.
 *
 * ## The one thing the file cannot carry, and why it is said out loud
 *
 * The console's own record **does** carry a secret's real value — `serialize`
 * calls `ak_params_get_value` on purpose (`ak_params.c:451`), because an
 * aircraft has to be able to remember its own Wi-Fi password. The wire cannot:
 * `param get` answers with `ak_params_get_text`, which substitutes `***` for a
 * secret (`ak_params.c:379-386`, called from `ak_proto.c:560`).
 *
 * So this app's file is the same *format* as the flash record and not the same
 * *content*, and the difference is exactly the secrets. Two consequences, and
 * both are handled by refusing rather than by guessing:
 *
 *  - **Export omits** any row whose value is the board's mask, and says how many
 *    it omitted. It does not write `wifi_password=***`, which would be a file
 *    that, replayed, sets the password to three asterisks.
 *  - **Import refuses** a line whose value is the mask, for the same reason in
 *    the other direction, and counts it rather than dropping it silently.
 *
 * The rule is keyed on the mask string rather than on `meta.secret` because a
 * board that answers `param get` but not `param info` has no `secret` flag to
 * read, and the mask is in the bytes either way. A value that a person typed and
 * that happens to *be* `***` is therefore indistinguishable from a secret, and
 * is treated as one — skipped, and named in the report, which is the only
 * honest resolution of an ambiguity the wire created.
 */

/** What the firmware substitutes for a secret's value. */
export const MASK = '***';

export interface Exported {
  readonly text: string;
  /** Rows written into the file. */
  readonly written: number;
  /** Rows left out because the board sent its mask rather than a value. */
  readonly masked: readonly string[];
  /** Rows left out because the board has not sent a value for them yet. */
  readonly unread: readonly string[];
  /** Rows left out because their value cannot survive a line-based format. */
  readonly unrepresentable: readonly string[];
}

/** A value the format cannot hold: a newline ends the line it is on. */
function isOneLine(value: string): boolean {
  return !value.includes('\n') && !value.includes('\r');
}

/**
 * The whole file, from the board's live values.
 *
 * Read from `boardValue` and never from `edited`: a backup is a copy of what the
 * aircraft is holding, not of what somebody has typed into a box and not sent.
 * Staged edits are visible on every parameter tab and are a different thing.
 */
export function exportText(snapshot: SessionSnapshot, nowIso: string): Exported {
  const rows = snapshot.parameters;
  const masked: string[] = [];
  const unread: string[] = [];
  const unrepresentable: string[] = [];
  const lines: string[] = [];

  for (const row of rows) {
    if (row.boardValue === null) {
      unread.push(row.name);
      continue;
    }
    if (row.boardValue === MASK) {
      masked.push(row.name);
      continue;
    }
    if (!isOneLine(row.boardValue)) {
      unrepresentable.push(row.name);
      continue;
    }
    lines.push(`${row.name}=${row.boardValue}`);
  }

  const identity = snapshot.identity;
  const hash = identity?.configHash ?? null;
  const header = [
    '# AerialKit configuration',
    '#',
    // `key: value`, not `key=value`. A comment line containing the separator
    // would be read by `ak_params_deserialize` as a parameter named `# product`
    // and counted among the names that build does not have — a file that
    // reports its own header as an unknown parameter. A test walks these lines
    // and fails if one of them grows a separator.
    `# product: ${identity?.product ?? 'unknown'}`,
    `# protocol: ${identity?.protocolVersion ?? 'unknown'}`,
    `# config_hash: ${hash === null ? 'not reported' : `${hash} (0x${(hash >>> 0).toString(16)})`}`,
    `# written: ${nowIso}`,
    `# parameters: ${lines.length} written of ${rows.length} on the board`,
    '#',
    '# One name and one value per line, the format the firmware writes and reads',
    '# back. Comments begin with a hash mark.',
    '#',
    `# ${masked.length} row${masked.length === 1 ? '' : 's'} omitted: the board sends its mask`,
    '# for a secret rather than the value, because a secret is one the firmware',
    '# never prints. The console\'s saved record does carry the real value, so a',
    '# file from here and the record in flash are the same format and not the',
    '# same content. Restoring this file leaves those rows at whatever the board',
    '# is holding; it does not blank them.',
    ...(unread.length > 0
      ? [`# ${unread.length} row${unread.length === 1 ? '' : 's'} omitted: the board has not sent a value`]
      : []),
    ...(unrepresentable.length > 0
      ? [`# ${unrepresentable.length} value${unrepresentable.length === 1 ? '' : 's'} omitted: it is not one line`]
      : []),
    ...(masked.length > 0 ? [`# masked: ${masked.join(', ')}`] : []),
    ...(unread.length > 0 ? [`# unread: ${unread.join(', ')}`] : []),
    ...(unrepresentable.length > 0 ? [`# unrepresentable: ${unrepresentable.join(', ')}`] : []),
    '',
  ];

  return { text: [...header, ...lines, ''].join('\n'), written: lines.length, masked, unread, unrepresentable };
}

export interface Parsed {
  /** `name=value` lines, in file order. */
  readonly entries: readonly { readonly name: string; readonly value: string }[];
  /** `key: value` comment pairs, for the header this app writes. Absent keys
   *  are absent — a console-written file has no header at all and that is not
   *  an error. */
  readonly header: ReadonlyMap<string, string>;
  /** Lines that were neither blank, nor a comment, nor a name and a value. */
  readonly malformed: number;
}

/** Read a file back. The inverse of `exportText`, and deliberately as forgiving
 *  as `ak_params_deserialize`: an unknown name is a fact to report, not a reason
 *  to refuse the file. */
export function parseText(text: string): Parsed {
  const entries: { name: string; value: string }[] = [];
  const header = new Map<string, string>();
  let malformed = 0;

  for (const raw of text.split('\n')) {
    const line = raw.replace(/\r$/, '');
    if (line.trim() === '') continue;
    if (line.startsWith('#')) {
      const pair = /^#\s*([a-z_]+):\s*(.*)$/.exec(line);
      if (pair !== null && pair[1] !== undefined && pair[2] !== undefined) {
        header.set(pair[1], pair[2]);
      }
      continue;
    }
    const at = line.indexOf('=');
    if (at <= 0) {
      malformed++;
      continue;
    }
    entries.push({ name: line.slice(0, at), value: line.slice(at + 1) });
  }

  return { entries, header, malformed };
}

export interface RestoreReport {
  /** Values that differ from the board's and were staged for sending. */
  readonly staged: number;
  /** Values the file agreed with the board on; nothing to send. */
  readonly same: number;
  /** Names in the file this board does not have. */
  readonly unknown: readonly string[];
  /** Values the file gave as the mask; not staged, and named. */
  readonly masked: readonly string[];
  /** Rows the board has not reported a value for, so there was nothing to
   *  compare against. */
  readonly unread: readonly string[];
  /** Lines that were neither a comment nor a name and a value. */
  readonly malformed: number;
  /** The hash the file's header carried, and the board's, when both are known. */
  readonly fileHash: string | null;
  readonly boardHash: string | null;
}

/**
 * Stage the file's values onto the board's rows.
 *
 * **It stages rather than writes.** Nothing here sends anything: the values
 * land on the same rows a person would have typed into, and the same two acts
 * finish the job — "Send all staged", then save. That is the difference between
 * this and a restore that writes ninety rows the instant a file is picked, and
 * it is the reason a bad file costs a review rather than an aircraft.
 */
export function stageRestore(
  snapshot: SessionSnapshot,
  parsed: Parsed,
  actions: ParameterActions,
): RestoreReport {
  const rows = snapshot.parameters;
  const unknown: string[] = [];
  const masked: string[] = [];
  const unread: string[] = [];
  let staged = 0;
  let same = 0;

  for (const entry of parsed.entries) {
    const row = rows.find((candidate) => candidate.name === entry.name);
    if (row === undefined) {
      unknown.push(entry.name);
      continue;
    }
    if (entry.value === MASK) {
      // The other half of the export rule. A file carrying `wifi_password=***`
      // is a file that would set the password to three asterisks, so the value
      // is refused here rather than sent and discovered at the next join.
      masked.push(entry.name);
      continue;
    }
    if (row.boardValue === null) {
      unread.push(row.name);
      continue;
    }
    if (entry.value === row.boardValue) {
      same++;
      continue;
    }
    actions.edit(row.index, entry.value);
    staged++;
  }

  const boardHash = snapshot.identity?.configHash;
  return {
    staged,
    same,
    unknown,
    masked,
    unread,
    malformed: parsed.malformed,
    fileHash: parsed.header.get('config_hash') ?? null,
    boardHash: boardHash === null || boardHash === undefined ? null : String(boardHash),
  };
}

/** A filename that sorts by time and says which board it came from. */
export function fileNameFor(snapshot: SessionSnapshot, nowIso: string): string {
  const product = snapshot.identity?.product ?? 'aerialkit';
  return `${product}-parameters-${nowIso.slice(0, 19).replace(/[:T]/g, '-')}.txt`;
}

/** Read a chosen file's text (FileReader where `Blob.text` is missing). */
function readFileText(file: File): Promise<string> {
  if (typeof file.text === 'function') return file.text();
  return new Promise((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => resolve(String(reader.result ?? ''));
    reader.onerror = () => reject(reader.error ?? new Error(`could not read ${file.name}`));
    reader.readAsText(file);
  });
}

function looksLikeJson(fileName: string, text: string): boolean {
  const trimmed = text.trimStart();
  if (trimmed === '') return false;
  if (fileName.toLowerCase().endsWith('.json') && (trimmed.startsWith('{') || trimmed.startsWith('['))) {
    return true;
  }
  if (!trimmed.startsWith('{') && !trimmed.startsWith('[')) return false;
  try {
    const value = JSON.parse(trimmed);
    return value !== null && typeof value === 'object';
  } catch {
    return /^[[{]\s*(?:"|\]|\})/.test(trimmed);
  }
}

export function BackupView({
  snapshot,
  actions,
  busy,
}: {
  snapshot: SessionSnapshot;
  actions: ParameterActions;
  /** A restore stages onto the same rows a typed edit does, so the same busy
   *  flag closes both while the board is mid-exchange. */
  busy: boolean;
}) {
  const [report, setReport] = useState<RestoreReport | null>(null);
  const [picked, setPicked] = useState<string | null>(null);
  const [error, setError] = useState<string | null>(null);
  const file = useRef<HTMLInputElement>(null);
  const rows = snapshot.parameters;

  const nowIso = () => new Date().toISOString();

  const save = () => {
    const exported = exportText(snapshot, nowIso());
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([exported.text], { type: 'text/plain' }));
    link.download = fileNameFor(snapshot, nowIso());
    link.click();
    URL.revokeObjectURL(link.href);
  };

  const restore = async (chosen: File) => {
    setError(null);
    setReport(null);
    setPicked(chosen.name);
    try {
      const text = await readFileText(chosen);
      if (looksLikeJson(chosen.name, text)) {
        setError(
          `${chosen.name} looks like JSON. Backup uses the firmware's plain name=value text format instead of JSON. Nothing was staged.`,
        );
        return;
      }
      const parsed = parseText(text);
      if (parsed.entries.length === 0 && parsed.malformed > 0) {
        setError(
          `${chosen.name} contains no valid name=value parameter lines (${parsed.malformed} malformed line${parsed.malformed === 1 ? '' : 's'} skipped). Nothing was staged.`,
        );
        return;
      }
      setReport(stageRestore(snapshot, parsed, actions));
    } catch (problem) {
      setError(`That file could not be read (${String(problem)}). Nothing was staged.`);
    }
  };

  const maskedCount = rows.filter((row) => row.boardValue === MASK).length;
  const unreadCount = rows.filter((row) => row.boardValue === null).length;
  const omissions = maskedCount + unreadCount;
  const hashMismatch =
    report !== null &&
    report.fileHash !== null &&
    report.boardHash !== null &&
    report.fileHash !== report.boardHash;
  const reportNeedsWarning =
    report !== null &&
    (hashMismatch ||
      report.unknown.length > 0 ||
      report.masked.length > 0 ||
      report.unread.length > 0 ||
      report.malformed > 0 ||
      (report.staged === 0 && report.same === 0));

  return (
    <div className="stack" style={{ marginTop: 0 }}>
      <Panel title="Save the board's table" note={`${rows.length} rows`}>
        <p className="muted small">One <code>name</code> and value per line, the same format the firmware saves.</p>
        <div className="row">
          <Button
            type="button"
            icon="download"
            onClick={save}
            disabled={rows.length === 0 || rows.every((row) => row.boardValue === null)}
          >
            Save to file
          </Button>
          <span className="small muted">
            {rows.length === 0
              ? 'The board’s table has not been read yet.'
              : `${rows.length - omissions} rows will be written.`}
          </span>
        </div>
        {omissions > 0 && rows.length > 0 && (
          <p className="small muted" style={{ marginBottom: 0 }}>
            {maskedCount > 0 && (
              <>
                {maskedCount} secret row{maskedCount === 1 ? '' : 's'} will be left
                out, not written as the mask: the board sends <code>***</code> in place of a secret,
                and a line saying <code>{'wifi_password=***'}</code> would set the password to three
                asterisks if it were replayed. The console&rsquo;s saved record does carry the real
                value; this file cannot, because the wire never carries it.{' '}
              </>
            )}
            {unreadCount > 0 &&
              `${unreadCount} row(s) the board has not sent a value for will also be left out.`}
          </p>
        )}
      </Panel>

      <Panel title="Restore from a file" note={busy ? 'busy' : undefined}>
        <p className="muted small">Values are <strong>staged</strong> only. Nothing is sent until <em>Send all staged</em>, or kept until you save.</p>
        <div className="row">
          <Button
            type="button"
            icon="upload"
            onClick={() => file.current?.click()}
            disabled={rows.length === 0 || busy}
          >
            Choose a file
          </Button>
          {picked !== null && <span className="small muted">{picked}</span>}
        </div>
        <input
          ref={file}
          type="file"
          aria-label="Backup parameter file"
          accept="text/plain,.txt,.cfg,.conf"
          hidden
          onChange={(event) => {
            const chosen = event.target.files?.[0];
            if (chosen) void restore(chosen);
            event.target.value = '';
          }}
        />

        {error !== null && (
          <Notice intent="danger" role="alert">
            {error}
          </Notice>
        )}

        {report !== null && (
          <Notice intent={reportNeedsWarning ? 'warning' : 'none'} role="status">
            <p style={{ margin: 0 }}>
              {report.staged === 0 && report.same === 0 && report.unknown.length === 0 && report.masked.length === 0 && report.unread.length === 0 && report.malformed === 0
                ? `${picked} contained no name=value parameter lines. Nothing was staged.`
                : (
                  <>
                    {report.staged} value{report.staged === 1 ? '' : 's'} staged from {picked}
                    {report.same > 0 && `, ${report.same} already matched the board`}. Nothing has been
                    sent.
                  </>
                )}
            </p>
            {hashMismatch && (
              <p style={{ margin: '6px 0 0' }}>
                The file was written by a board whose configuration hash was{' '}
                <code>{report.fileHash}</code>; this board&rsquo;s is <code>{report.boardHash}</code>.
                Different builds — which is the case a restore is most useful in and also the one
                where the names below matter.
              </p>
            )}
            {report.unknown.length > 0 && (
              <p style={{ margin: '6px 0 0' }}>
                {report.unknown.length} name{report.unknown.length === 1 ? '' : 's'} this board does
                not have: {report.unknown.slice(0, 8).join(', ')}
                {report.unknown.length > 8 ? '…' : ''}.
              </p>
            )}
            {report.masked.length > 0 && (
              <p style={{ margin: '6px 0 0' }}>
                {report.masked.length} line{report.masked.length === 1 ? '' : 's'} gave{' '}
                <code>***</code> as the value ({report.masked.slice(0, 8).join(', ')}
                {report.masked.length > 8 ? '…' : ''}) and {report.masked.length === 1 ? 'was' : 'were'}{' '}
                not staged. That is the board&rsquo;s mask, not a value: sending it would set the row
                to three asterisks. Those rows keep whatever the board is holding.
              </p>
            )}
            {report.unread.length > 0 && (
              <p style={{ margin: '6px 0 0' }}>
                {report.unread.length} row{report.unread.length === 1 ? '' : 's'} the board has not
                reported a value for: {report.unread.slice(0, 8).join(', ')}
                {report.unread.length > 8 ? '…' : ''}.
              </p>
            )}
            {report.malformed > 0 && (
              <p style={{ margin: '6px 0 0' }}>
                {report.malformed} line{report.malformed === 1 ? '' : 's'} in the file {report.malformed === 1 ? 'was' : 'were'}{' '}
                neither a comment nor a name and a value, and {report.malformed === 1 ? 'was' : 'were'}{' '}
                skipped.
              </p>
            )}
          </Notice>
        )}
      </Panel>
    </div>
  );
}
