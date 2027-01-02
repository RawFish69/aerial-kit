import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';

function normalizeBase(raw: string | undefined): string {
  const value = (raw ?? '/').trim();
  if (value === '' || value === '/') return '/';
  return '/' + value.replace(/^\/+/, '').replace(/\/+$/, '') + '/';
}

const HERE = path.dirname(fileURLToPath(import.meta.url));
const MESHES_ROOT = path.resolve(HERE, '../../assets/meshes');
const BRAND_ROOT = path.resolve(HERE, '../configurator/public/brand');

/**
 * Fixed-wing CAD bundles served directly from the repo's shared `assets/meshes/`.
 * Quadrotor visuals currently use the procedural 5-inch airframe model.
 */
const CAD_BUNDLES = ['twin_1104', 'single_2205'] as const;
const ALLOWED_MESH_EXTS = new Set(['.msh', '.png', '.json']);
const MIME_BY_EXT: Record<string, string> = {
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.msh': 'application/octet-stream',
  '.svg': 'image/svg+xml',
};

function serveRepoAssets(base: string): Plugin {
  const modelsPrefix = `${base}models/`;
  const brandPrefix = `${base}brand/`;
  return {
    name: 'serve-repo-assets',
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        const rawUrl = (req.url ?? '').split('?')[0] ?? '';

        if (rawUrl.startsWith(modelsPrefix)) {
          const rel = rawUrl.slice(modelsPrefix.length);
          const parts = rel.split('/');
          if (parts.length !== 2) {
            next();
            return;
          }
          const [bundle, file] = parts;
          if (
            !bundle ||
            !CAD_BUNDLES.includes(bundle as (typeof CAD_BUNDLES)[number]) ||
            !file ||
            file.includes('..')
          ) {
            next();
            return;
          }
          const ext = path.extname(file).toLowerCase();
          if (!ALLOWED_MESH_EXTS.has(ext)) {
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
          return;
        }

        if (rawUrl.startsWith(brandPrefix)) {
          const file = rawUrl.slice(brandPrefix.length);
          if (!file || file.includes('/') || file.includes('..')) {
            next();
            return;
          }
          const ext = path.extname(file).toLowerCase();
          if (ext !== '.svg') {
            next();
            return;
          }
          const full = path.join(BRAND_ROOT, file);
          if (!fs.existsSync(full) || !fs.statSync(full).isFile()) {
            next();
            return;
          }
          res.statusCode = 200;
          res.setHeader('Content-Type', MIME_BY_EXT[ext] ?? 'image/svg+xml');
          fs.createReadStream(full).pipe(res);
          return;
        }

        next();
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
          if (!ALLOWED_MESH_EXTS.has(ext)) continue;
          const srcFile = path.join(srcDir, entry);
          if (fs.statSync(srcFile).isFile()) {
            fs.copyFileSync(srcFile, path.join(dstDir, entry));
          }
        }
      }
      if (fs.existsSync(BRAND_ROOT)) {
        const dstBrand = path.join(outDir, 'brand');
        fs.mkdirSync(dstBrand, { recursive: true });
        for (const entry of fs.readdirSync(BRAND_ROOT)) {
          if (path.extname(entry).toLowerCase() !== '.svg') continue;
          const srcFile = path.join(BRAND_ROOT, entry);
          if (fs.statSync(srcFile).isFile()) {
            fs.copyFileSync(srcFile, path.join(dstBrand, entry));
          }
        }
      }
    },
  };
}

const base = normalizeBase(process.env.AK_BASE);

export default defineConfig({
  base,
  plugins: [react(), serveRepoAssets(base)],
  build: {
    outDir: 'dist',
    sourcemap: true,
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
