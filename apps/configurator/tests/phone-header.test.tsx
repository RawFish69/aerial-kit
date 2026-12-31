import { render, screen } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { App } from '../src/ui/App';

/** A window that answers every max-width query as a phone would. */
function onAPhone() {
  vi.stubGlobal('matchMedia', (query: string) => ({
    matches: query.startsWith('(max-width'),
    addEventListener: () => {},
    removeEventListener: () => {},
  }));
}

afterEach(() => vi.unstubAllGlobals());

describe('the header on a phone', () => {
  it('keeps the armed state, Save to flash and Disconnect out, and folds the rest into a menu', async () => {
    onAPhone();
    const user = userEvent.setup();
    render(<App />);

    expect(screen.getByRole('button', { name: 'Flight controller' })).toHaveTextContent('Controller');
    await user.click(screen.getByRole('button', { name: 'Open demo' }));
    expect(await screen.findByRole('button', { name: 'Disconnect' })).toBeInTheDocument();
    expect(screen.getByRole('button', { name: /^Save to flash/ })).toBeInTheDocument();
    expect(document.querySelector('.topbar .armed')).not.toBeNull();
    expect(screen.queryByRole('button', { name: 'Re-read table' })).toBeNull();
    expect(screen.queryByRole('link', { name: 'Docs' })).toBeNull();

    await user.click(screen.getByRole('button', { name: 'More' }));
    expect(await screen.findByRole('menuitem', { name: 'Re-read table' })).toBeInTheDocument();
    expect(screen.getByRole('menuitem', { name: 'Classic' })).toBeInTheDocument();
    expect(screen.getByRole('menuitem', { name: 'Docs' })).toBeInTheDocument();
  }, 20000);
});
