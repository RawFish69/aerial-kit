/**
 * The four looks: Modern (dark, the default), Light (Modern in light colours),
 * Classic (Windows XP style) and OG (Windows 95/98 style). Light shares Modern's
 * layout (`data-theme="modern light"`) and OG shares Classic's window
 * (`data-theme="classic og"`). The choice is a per-browser convenience, so it
 * lives in localStorage and the page works the same when storage is unavailable.
 */

export type Theme = 'modern' | 'light' | 'classic' | 'og';

const KEY = 'aerialkit.theme';

export const THEMES: ReadonlyArray<{ readonly id: Theme; readonly label: string }> = [
  { id: 'modern', label: 'Modern' },
  { id: 'light', label: 'Light' },
  { id: 'classic', label: 'Classic' },
  { id: 'og', label: 'OG' },
];

export function isModernTheme(theme: Theme): boolean {
  return theme === 'modern' || theme === 'light';
}

export function loadTheme(): Theme {
  try {
    const stored = localStorage.getItem(KEY);
    return stored === 'light' || stored === 'classic' || stored === 'og' ? stored : 'modern';
  } catch {
    return 'modern';
  }
}

export function applyTheme(theme: Theme): () => void {
  document.documentElement.dataset.theme =
    theme === 'og' ? 'classic og' : theme === 'light' ? 'modern light' : theme;
  document.documentElement.style.colorScheme = theme === 'modern' ? 'dark' : 'light';
  // Blueprint's dark class on body, so portals (popovers, toasts) follow it.
  // Modern is dark by default; Light, Classic and OG are light.
  document.body.classList.toggle('bp5-dark', theme === 'modern');
  try {
    localStorage.setItem(KEY, theme);
  } catch {
    // Private windows and blocked storage: the theme still applies for this visit.
  }
  return () => {};
}
