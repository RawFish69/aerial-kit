import fs from 'node:fs';
import path from 'node:path';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { applyTheme, isModernTheme, loadTheme } from '../src/ui/theme';

const STYLES_DIR = path.resolve(__dirname, '../src/styles');

function parseBlockTokens(css: string, selector: string): Record<string, string> {
  const escaped = selector.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
  const match = new RegExp(`${escaped}\\s*\\{([^}]*)\\}`).exec(css);
  if (!match) return {};
  const tokens: Record<string, string> = {};
  for (const decl of match[1]!.matchAll(/(--[a-z0-9-]+)\s*:\s*([^;]+);/gi)) {
    tokens[decl[1]!] = decl[2]!.trim();
  }
  return tokens;
}

function relativeLuminance(hex: string): number {
  const clean = hex.replace('#', '');
  const channel = (offset: number) => {
    const v = Number.parseInt(clean.slice(offset, offset + 2), 16) / 255;
    return v <= 0.03928 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4;
  };
  return 0.2126 * channel(0) + 0.7152 * channel(2) + 0.0722 * channel(4);
}

function contrastRatio(fg: string, bg: string): number {
  const a = relativeLuminance(fg);
  const b = relativeLuminance(bg);
  const [hi, lo] = a >= b ? [a, b] : [b, a];
  return (hi + 0.05) / (lo + 0.05);
}

beforeEach(() => {
  localStorage.clear();
  delete document.documentElement.dataset.theme;
  document.documentElement.style.colorScheme = '';
  document.body.classList.remove('bp5-dark');
});

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe('configurator theme defaults', () => {
  it('defaults to dark Modern regardless of system color scheme', () => {
    vi.stubGlobal('matchMedia', (query: string) => ({
      matches: query.includes('prefers-color-scheme: light'),
      addEventListener: () => {},
      removeEventListener: () => {},
    }));

    expect(loadTheme()).toBe('modern');
    expect(isModernTheme('modern')).toBe(true);

    applyTheme('modern');
    expect(document.documentElement.dataset.theme).toBe('modern');
    expect(document.documentElement.style.colorScheme).toBe('dark');
    expect(document.body.classList.contains('bp5-dark')).toBe(true);
    expect(localStorage.getItem('aerialkit.theme')).toBe('modern');
  });

  it('falls back to Modern on unknown stored values and tolerates blocked storage', () => {
    localStorage.setItem('aerialkit.theme', 'sepia');
    expect(loadTheme()).toBe('modern');

    vi.spyOn(Storage.prototype, 'getItem').mockImplementation(() => {
      throw new DOMException('blocked', 'SecurityError');
    });
    vi.spyOn(Storage.prototype, 'setItem').mockImplementation(() => {
      throw new DOMException('blocked', 'SecurityError');
    });
    expect(loadTheme()).toBe('modern');
    expect(() => applyTheme('light')).not.toThrow();
    expect(document.documentElement.dataset.theme).toBe('modern light');
    expect(document.documentElement.style.colorScheme).toBe('light');
    expect(document.body.classList.contains('bp5-dark')).toBe(false);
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

  it('keeps dark Modern and Light Modern tokens above WCAG AA contrast and preserves viewport tag intents', () => {
    const baseCss = fs.readFileSync(path.join(STYLES_DIR, 'base.css'), 'utf8');
    const modernCss = fs.readFileSync(path.join(STYLES_DIR, 'modern.css'), 'utf8');
    const classicCss = fs.readFileSync(path.join(STYLES_DIR, 'classic.css'), 'utf8');

    const baseTokens = parseBlockTokens(baseCss, ':root');
    const darkTokens = { ...baseTokens, ...parseBlockTokens(modernCss, "[data-theme~='modern']") };
    const lightTokens = { ...darkTokens, ...parseBlockTokens(modernCss, "[data-theme~='light']") };

    const textPairs: ReadonlyArray<readonly [string, string, number]> = [
      ['--ink', '--paper', 4.5],
      ['--ink', '--surface', 4.5],
      ['--ink', '--raised', 4.5],
      ['--ink', '--sunken', 4.5],
      ['--ink-soft', '--surface', 4.5],
      ['--ink-faint', '--surface', 4.5],
      ['--ink-faint', '--sunken', 4.5],
      ['--ink-faint', '--raised', 4.5],
      ['--ink-faint', '--accent-soft', 4.5],
      ['--accent', '--surface', 4.5],
      ['--on-accent', '--accent', 4.5],
      ['--on-accent-soft', '--accent-soft', 4.5],
      ['--select', '--surface', 4.5],
      ['--select', '--sunken', 4.5],
      ['--target', '--surface', 4.5],
      ['--target', '--sunken', 4.5],
      ['--caution', '--surface', 4.5],
      ['--caution', '--sunken', 4.5],
      ['--warning', '--surface', 4.5],
      ['--warning', '--sunken', 4.5],
      ['--ok-ink', '--ok-bg', 4.5],
      ['--on-ok', '--ok-fill', 4.5],
      ['--warn-ink', '--warn-bg', 4.5],
      ['--on-warn', '--warn-fill', 4.5],
      ['--danger-ink', '--danger-bg', 4.5],
      ['--on-danger', '--danger-fill', 4.5],
      ['--normal', '--surface', 4.5],
      ['--normal', '--sunken', 4.5],
      ['--horizon-ink', '--sky', 4.5],
      ['--horizon-ink', '--ground', 4.5],
      ['--horizon-symbol', '--sky', 4.5],
      ['--horizon-symbol', '--ground', 4.5],
      ['--rule-strong', '--surface', 3.0],
      ['--rule-strong', '--sunken', 3.0],
    ];

    for (const [name, tokens] of [
      ['dark Modern', darkTokens],
      ['Light Modern', lightTokens],
    ] as const) {
      for (const [fgKey, bgKey, minRatio] of textPairs) {
        const fg = tokens[fgKey];
        const bg = tokens[bgKey];
        expect(fg, `${name} missing ${fgKey}`).toMatch(/^#[0-9a-f]{6}$/i);
        expect(bg, `${name} missing ${bgKey}`).toMatch(/^#[0-9a-f]{6}$/i);
        expect(
          contrastRatio(fg!, bg!),
          `${name}: ${fgKey} (${fg}) on ${bgKey} (${bg})`,
        ).toBeGreaterThanOrEqual(minRatio);
      }
    }

    // Neutral viewport tag overrides must not clobber success/warning intents in any theme.
    expect(modernCss).toContain(".viewport .bp5-tag:not([class*='bp5-intent-'])");
    expect(modernCss).toContain(".viewport .bp5-tag.bp5-minimal.bp5-intent-warning");
    expect(classicCss).toContain('.viewport .bp5-tag:not([class*="bp5-intent-"])');
    expect(classicCss).toContain('.viewport .bp5-tag.bp5-intent-warning');
    expect(modernCss).toContain('table.grid tr.output-held td');
    expect(modernCss).toContain(':is(.preflight-lines, .preflight-count) code');
    expect(modernCss).toContain('.bp5-html-table.params tr.edited td.actions .bp5-button.bp5-minimal:not(:disabled)');
    expect(modernCss).toContain('.flash-scroll:focus-visible');

    // Wave 3 polish invariants: active/outlined buttons, disabled viewport buttons,
    // bordered Blackbox tables, callout links, bare inputs, .bad, and preflight FAIL line.
    expect(baseCss).toContain('.bad {');
    expect(baseCss).toContain('.preflight-lines li.verdict-0 { color: var(--danger-ink); background: var(--danger-bg);');
    expect(baseCss).toContain('.preflight-count.verdict-1 code');
    expect(modernCss).toContain(".bp5-button.bp5-active:not([class*='bp5-intent-'])");
    expect(modernCss).toContain(".bp5-button.bp5-outlined:not([class*='bp5-intent-']):not(.bp5-active)");
    expect(modernCss).toContain(".viewport .bp5-button:is(:disabled, .bp5-disabled)");
    expect(modernCss).toContain(".bp5-html-table.bp5-html-table-bordered");
    expect(modernCss).toContain(".bp5-callout a { color: inherit; text-decoration: underline; }");
    expect(modernCss).toContain(":is(input[type='text'], input[type='number']):not(.bp5-input)");

    // Demo airframe switcher stays styled and legible in dark Modern, Light, Classic, and OG.
    expect(modernCss).toContain("[data-theme~='modern'] .viewport .viewport-demo-switcher");
    expect(modernCss).toContain("[data-theme~='modern'] .viewport .viewport-demo-switcher .bp5-button.bp5-active:not(:disabled):not(.bp5-disabled)");
    expect(modernCss).toContain("[data-theme~='modern'] .viewport .viewport-demo-switcher .bp5-button:not(.bp5-active):not(:disabled):not(.bp5-disabled)");
    expect(modernCss).toContain("[data-theme~='light'] .viewport .viewport-demo-switcher");
    expect(modernCss).toContain("[data-theme~='light'] .viewport .viewport-demo-switcher .bp5-button.bp5-active:not(:disabled):not(.bp5-disabled)");
    expect(modernCss).toContain("[data-theme~='light'] .viewport .viewport-demo-switcher .bp5-button:not(.bp5-active):not(:disabled):not(.bp5-disabled)");
    expect(classicCss).toContain('[data-theme~="classic"] .viewport .viewport-demo-switcher');
    expect(classicCss).toContain('[data-theme~="classic"] .viewport .viewport-demo-switcher .bp5-button.bp5-active');
    expect(classicCss).toContain('html[data-theme~="og"] .viewport .viewport-demo-switcher');
    expect(classicCss).toContain('html[data-theme~="og"] .viewport .viewport-demo-switcher .bp5-button.bp5-active');

    // Switcher foreground/background contrast >= 4.5 across all four themes (including disabled states).
    expect(contrastRatio('#c8d0dc', '#101215')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#eceef2', '#101215')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#9aa4b2', '#1b2028')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#06294d', '#8fc0ff')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#444a54', '#ffffff')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#17191d', '#ffffff')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#59606b', '#e6ebf2')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#ffffff', '#0b5cad')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#000000', '#ece9d8')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#000000', '#c1d2ee')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#000000', '#c0c0c0')).toBeGreaterThanOrEqual(4.5);
    expect(contrastRatio('#ffffff', '#000080')).toBeGreaterThanOrEqual(4.5);
  });
});
