import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';

// The site is meant to be hosted under a subpath of the owner's website, so the
// base is a build-time decision rather than a hardcoded '/'. Vite rewrites every
// asset URL from it; this app never builds an absolute path of its own.
//
//   AK_BASE=/aerialkit/configurator/ npm run build
//
// A base that does not both start and end with '/' is the classic way a subpath
// deployment 404s on its own assets, so it is normalized here rather than
// trusted.
function normalizeBase(raw: string | undefined): string {
  const value = (raw ?? '/').trim();
  if (value === '' || value === '/') return '/';
  return '/' + value.replace(/^\/+/, '').replace(/\/+$/, '') + '/';
}

const HERE = path.dirname(fileURLToPath(import.meta.url));
const MESHES_ROOT = path.resolve(HERE, '../../assets/meshes');
const CAD_BUNDLES = ['dc5', 'twin_1104', 'single_2205'] as const;
const ALLOWED_EXTS = new Set(['.msh', '.png', '.json']);
const MIME_BY_EXT: Record<string, string> = {
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.msh': 'application/octet-stream',
};

/**
 * Exposes the repo's shared simulation meshes (`assets/meshes/{dc5,twin_1104,single_2205}`)
 * under `${base}models/<bundle>/...` in dev and copies them into `dist/models/` at build
 * time so the configurator renders the real CAD airframes without duplicating binaries in git.
 */
function serveCadModels(base: string): Plugin {
  const prefix = `${base}models/`;
  return {
    name: 'serve-cad-models',
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        const rawUrl = (req.url ?? '').split('?')[0] ?? '';
        if (!rawUrl.startsWith(prefix)) {
          next();
          return;
        }
        const rel = rawUrl.slice(prefix.length);
        const parts = rel.split('/');
        if (parts.length !== 2) {
          next();
          return;
        }
        const [bundle, file] = parts;
        if (!bundle || !CAD_BUNDLES.includes(bundle as (typeof CAD_BUNDLES)[number]) || !file || file.includes('..')) {
          next();
          return;
        }
        const ext = path.extname(file).toLowerCase();
        if (!ALLOWED_EXTS.has(ext)) {
          next();
          return;
        }
        const full = path.join(MESHES_ROOT, bundle, file);
        if (!fs.existsSync(full) || !fs.statSync(full).isFile()) {
          next();
          return;
        }
        res.statusCode = 200;
        res.setHeader('Content-Type', MIME_BY_EXT[ext] ?? 'application/octet-stream');
        fs.createReadStream(full).pipe(res);
      });
    },
    writeBundle(options) {
      const outDir = options.dir ?? path.resolve(HERE, 'dist');
      for (const bundle of CAD_BUNDLES) {
        const srcDir = path.join(MESHES_ROOT, bundle);
        if (!fs.existsSync(srcDir)) continue;
        const dstDir = path.join(outDir, 'models', bundle);
        fs.mkdirSync(dstDir, { recursive: true });
        for (const entry of fs.readdirSync(srcDir)) {
          const ext = path.extname(entry).toLowerCase();
          if (!ALLOWED_EXTS.has(ext)) continue;
          const srcFile = path.join(srcDir, entry);
          if (fs.statSync(srcFile).isFile()) {
            fs.copyFileSync(srcFile, path.join(dstDir, entry));
          }
        }
      }
    },
  };
}

const base = normalizeBase(process.env.AK_BASE);

export default defineConfig({
  base,
  plugins: [react(), serveCadModels(base)],
  build: {
    outDir: 'dist',
    sourcemap: true,
    // No vendor chunk splitting: the app is small and one request is simpler to
    // reason about when checking a deployment.
    chunkSizeWarningLimit: 900,
  },
  test: {
    environment: 'jsdom',
    globals: true,
    minWorkers: 1,
    setupFiles: ['./vitest.setup.ts'],
    include: ['tests/**/*.test.{ts,tsx}'],
  },
});
