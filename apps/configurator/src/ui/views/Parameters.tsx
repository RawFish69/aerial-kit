import { Button, InputGroup, SegmentedControl } from '@blueprintjs/core';
import { useEffect, useMemo, useState } from 'react';
import { Feature, reasonFor } from '../../protocol/features';
import type { SessionSnapshot } from '../../session/types';
import { ParametersPanel, type ParameterActions } from '../panels';

type Filter = 'all' | 'changed' | 'staged';

/**
 * The parameter table with the tools around it: find a row by name or by what
 * it does, and narrow to what differs from the build defaults or what is staged.
 *
 * **Backing up and restoring is not here.** It was, in a JSON shape this app
 * made up, and it is on the **Backup** tab now in the firmware's own
 * `name=value` format — one surface, one format, and a file the console can
 * read. What is left here is finding and editing.
 */
export function ParametersView({
  snapshot,
  actions,
  busy,
  reviewEdits,
  onReviewEditsConsumed,
}: {
  snapshot: SessionSnapshot;
  actions: ParameterActions;
  busy: boolean;
  reviewEdits?: number;
  onReviewEditsConsumed?: () => void;
}) {
  const [query, setQuery] = useState('');
  const [filter, setFilter] = useState<Filter>('all');
  const [group, setGroup] = useState('all');
  useEffect(() => {
    if (reviewEdits) {
      setFilter('staged'); setQuery(''); setGroup('all');
      onReviewEditsConsumed?.();
    }
  }, [reviewEdits]);
  const rows = snapshot.parameters;

  const counts = useMemo(
    () => ({
      changed: rows.filter(differsFromDefault).length,
      staged: rows.filter((row) => row.edited !== null).length,
    }),
    [rows],
  );

  const groups = useMemo(() => Array.from(new Set(rows.map((row) => row.meta?.groupName ?? 'Undescribed'))).sort(), [rows]);
  const visible = useMemo(() => {
    const q = query.trim().toLowerCase();
    return rows.filter((row) => {
      if (group !== 'all' && (row.meta?.groupName ?? 'Undescribed') !== group) return false;
      if (filter === 'changed' && !differsFromDefault(row)) return false;
      if (filter === 'staged' && row.edited === null) return false;
      if (q === '') return true;
      return (
        row.name.toLowerCase().includes(q) ||
        (row.meta?.help ?? '').toLowerCase().includes(q) ||
        (row.meta?.groupName ?? '').toLowerCase().includes(q)
      );
    });
  }, [rows, query, filter, group]);

  return (
    <div className="params-view">
      <div className="params-tools">
        <InputGroup
          type="search"
          className="search"
          leftIcon="search"
          placeholder={`Search ${rows.length} parameters by name or description`}
          value={query}
          onChange={(event) => setQuery(event.target.value)}
          aria-label="Search parameters"
        />
        <label className="group-picker">
          <span className="small muted">Group</span>
          <select className="bp5-input" aria-label="Parameter group" value={group} onChange={(event) => setGroup(event.target.value)}>
            <option value="all">All groups</option>
            {groups.map((name) => <option key={name} value={name}>{name}</option>)}
          </select>
        </label>
        <SegmentedControl
          aria-label="Show"
          value={filter}
          onValueChange={(value) => setFilter(value as Filter)}
          options={[
            { label: 'All', value: 'all' },
            { label: `Not default (${counts.changed})`, value: 'changed' },
            { label: `Staged (${counts.staged})`, value: 'staged' },
          ]}
        />
      </div>

      <div className="params-summary">
        <span className="small muted" role="status">Showing {visible.length} of {rows.length} parameters</span>
        {counts.staged > 0 && (
          <Button minimal small icon="undo" disabled={busy} onClick={() => {
            for (const row of rows) if (row.edited !== null) actions.revert(row.index);
          }}>Discard all staged</Button>
        )}
      </div>

      {visible.length === 0 && rows.length > 0 ? (
        <p className="empty">
          No parameter matches{query !== '' ? ` “${query}”` : ''}
          {group !== 'all' ? ` in ${group}` : ''}
          {filter !== 'all' ? ` among the ${filter === 'changed' ? 'values that differ from the defaults' : 'staged values'}` : ''}.{' '}
          <Button type="button" minimal small intent="primary" onClick={() => { setQuery(''); setFilter('all'); setGroup('all'); }}>
            Show all
          </Button>
        </p>
      ) : (
        <ParametersPanel
          rows={visible}
          allRows={rows}
          permission={snapshot.permission}
          unsaved={snapshot.unsaved}
          busy={busy}
          resetReason={reasonFor(snapshot.identity?.features ?? null, Feature.PARAM_DEFAULT, 'param default')}
          actions={actions}
        />
      )}
    </div>
  );
}

function differsFromDefault(row: SessionSnapshot['parameters'][number]): boolean {
  if (row.meta === null || row.boardValue === null) return false;
  const a = Number(row.boardValue);
  const b = Number(row.meta.default);
  if (Number.isFinite(a) && Number.isFinite(b)) return a !== b;
  return row.boardValue !== row.meta.default;
}
