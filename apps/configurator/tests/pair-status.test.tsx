import { render, screen } from '@testing-library/react';
import { describe, expect, it } from 'vitest';
import { PairStatus } from '../src/ui/PairStatus';

const UID = '12:34:56:78:9a:bc';

describe('the TX and RX pairing message', () => {
  it.each([
    ['neither side read', null, null],
    ['only TX read', UID, null],
    ['only RX read', null, UID],
    ['both read and different', UID, 'aa:bb:cc:dd:ee:ff'],
  ])('claims nothing with %s', (_name, tx, rx) => {
    render(<PairStatus tx={tx} rx={rx} />);
    expect(screen.getByRole('status')).toHaveTextContent('Not verified yet');
    expect(screen.queryByText(/UIDs match/)).toBeNull();
  });

  it('reports a match when both were read and are equal', () => {
    render(<PairStatus tx={UID} rx={UID} />);
    expect(screen.getByRole('status')).toHaveTextContent('UIDs match');
  });
});
