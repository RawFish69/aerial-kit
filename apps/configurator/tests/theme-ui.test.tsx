import { cleanup, render, screen } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { App } from '../src/ui/App';

beforeEach(() => {
  localStorage.clear();
  delete document.documentElement.dataset.theme;
  document.documentElement.style.colorScheme = '';
  document.body.classList.remove('bp5-dark');
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

describe('App theme persistence', () => {
  it('mounts in dark Modern even when OS prefers light color scheme', () => {
    vi.stubGlobal('matchMedia', (query: string) => ({
      matches: query.includes('prefers-color-scheme: light'),
      addEventListener: () => {},
      removeEventListener: () => {},
    }));

    render(<App />);
    expect(screen.getByRole('combobox', { name: 'Theme' })).toHaveValue('modern');
    expect(document.documentElement.dataset.theme).toBe('modern');
    expect(document.documentElement.style.colorScheme).toBe('dark');
    expect(document.body.classList.contains('bp5-dark')).toBe(true);
    expect(localStorage.getItem('aerialkit.theme')).toBe('modern');
  });

  it('persists switches across Light, Classic, OG, and restores Modern on remount', async () => {
    const user = userEvent.setup();
    const first = render(<App />);

    // Default dark Modern -> Light via the top-bar selector.
    const picker = screen.getByRole('combobox', { name: 'Theme' });
    expect(picker).toHaveValue('modern');
    await user.selectOptions(picker, 'light');
    expect(document.documentElement.dataset.theme).toBe('modern light');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(document.body.classList.contains('bp5-dark')).toBe(false);
    expect(localStorage.getItem('aerialkit.theme')).toBe('light');
    first.unmount();

    // Remount restores Light from localStorage.
    const second = render(<App />);
    expect(screen.getByRole('combobox', { name: 'Theme' })).toHaveValue('light');
    expect(document.documentElement.dataset.theme).toBe('modern light');

    // Switch Light -> Classic (switches to XP chrome, where theme lives in View menu).
    await user.selectOptions(screen.getByRole('combobox', { name: 'Theme' }), 'classic');
    expect(document.documentElement.dataset.theme).toBe('classic');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(document.body.classList.contains('bp5-dark')).toBe(false);
    expect(localStorage.getItem('aerialkit.theme')).toBe('classic');

    // Switch Classic -> OG via Classic's View menu.
    await user.click(screen.getByRole('button', { name: 'View' }));
    await user.click(await screen.findByRole('menuitem', { name: 'OG theme' }));
    expect(document.documentElement.dataset.theme).toBe('classic og');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(localStorage.getItem('aerialkit.theme')).toBe('og');
    second.unmount();

    // Remount restores OG, then restore Modern via the View menu.
    render(<App />);
    expect(document.documentElement.dataset.theme).toBe('classic og');
    await user.click(screen.getByRole('button', { name: 'View' }));
    await user.click(await screen.findByRole('menuitem', { name: 'Modern theme' }));
    expect(document.documentElement.dataset.theme).toBe('modern');
    expect(document.documentElement.style.colorScheme).toBe('dark');
    expect(document.body.classList.contains('bp5-dark')).toBe(true);
    expect(localStorage.getItem('aerialkit.theme')).toBe('modern');
  }, 20000);
});
