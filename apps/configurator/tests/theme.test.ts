import { beforeEach, describe, expect, it } from 'vitest';
import { applyTheme, isModernTheme, loadTheme } from '../src/ui/theme';

beforeEach(() => {
  localStorage.clear();
  delete document.documentElement.dataset.theme;
  document.documentElement.style.colorScheme = '';
  document.body.classList.remove('bp5-dark');
});

describe('configurator theme defaults', () => {
  it('defaults to dark Modern regardless of system color scheme', () => {
    expect(loadTheme()).toBe('modern');
    expect(isModernTheme('modern')).toBe(true);

    applyTheme('modern');
    expect(document.documentElement.dataset.theme).toBe('modern');
    expect(document.documentElement.style.colorScheme).toBe('dark');
    expect(document.body.classList.contains('bp5-dark')).toBe(true);
  });

  it('supports Light, Classic, and OG themes cleanly', () => {
    applyTheme('light');
    expect(isModernTheme('light')).toBe(true);
    expect(document.documentElement.dataset.theme).toBe('modern light');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(document.body.classList.contains('bp5-dark')).toBe(false);
    expect(loadTheme()).toBe('light');

    applyTheme('classic');
    expect(isModernTheme('classic')).toBe(false);
    expect(document.documentElement.dataset.theme).toBe('classic');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(document.body.classList.contains('bp5-dark')).toBe(false);

    applyTheme('og');
    expect(document.documentElement.dataset.theme).toBe('classic og');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(document.body.classList.contains('bp5-dark')).toBe(false);
  });
});
