import { Callout } from '@blueprintjs/core';

/**
 * Whether the TX and RX hold the same phrase-derived UID. Success is claimed
 * only when both were read back from a module and are identical; null means
 * that side has not been read, and two unread sides are not a match.
 */
export function PairStatus({ tx, rx }: { tx: string | null; rx: string | null }) {
  if (tx !== null && rx !== null && tx === rx) {
    return (
      <Callout intent="success" role="status">
        TX and RX phrase-derived UIDs match. Reconnect both boards, confirm both UIDs again, then run the
        two-board RF test.
      </Callout>
    );
  }
  return (
    <p className="bp5-text-muted pair-pending" role="status">
      {tx !== null && rx !== null
        ? 'Not verified yet: the TX and RX UIDs differ. Set the same phrase on both.'
        : 'Not verified yet: set the phrase on both TX and RX so each UID is read back.'}
    </p>
  );
}
