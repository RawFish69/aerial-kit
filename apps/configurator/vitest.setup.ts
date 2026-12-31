import '@testing-library/jest-dom/vitest';
import { webcrypto } from 'node:crypto';

// Browsers have crypto.subtle on every secure page; jsdom (and Node 18) does not.
if (globalThis.crypto?.subtle === undefined) {
  Object.defineProperty(globalThis, 'crypto', { value: webcrypto, configurable: true });
}
