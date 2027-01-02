import fs from 'node:fs';
import path from 'node:path';
import * as THREE from 'three';
import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  cadTargetForAirframe,
  disposeTexture,
  loadCadAirframe,
  parseMujocoMesh,
  toThreeCoords,
} from '../src/ui/views/cad-airframes';

const MESHES_ROOT = path.resolve(__dirname, '../../../assets/meshes');

function mockAssetFetch() {
  return vi.spyOn(globalThis, 'fetch').mockImplementation(async (input) => {
    const url = String(input);
    const match = /models\/(dc5|twin_1104|single_2205)\/([^/?#]+)$/.exec(url);
    if (!match) {
      return new Response('not found', { status: 404 });
    }
    const full = path.join(MESHES_ROOT, match[1]!, match[2]!);
    if (!fs.existsSync(full)) {
      return new Response('not found', { status: 404 });
    }
    const bytes = fs.readFileSync(full);
    return new Response(bytes, { status: 200 });
  });
}

afterEach(() => {
  vi.restoreAllMocks();
});

describe('CAD airframe meshes for the 3D attitude view', () => {
  it('maps FLU and FRD coordinates to Three.js (+X right, +Y up, -Z nose)', () => {
    expect(toThreeCoords(1, 0, 0, 'flu')).toEqual([-0, 0, -1]);
    expect(toThreeCoords(0, 1, 0, 'flu')).toEqual([-1, 0, -0]);
    expect(toThreeCoords(0, 0, 1, 'flu')).toEqual([-0, 1, -0]);

    expect(toThreeCoords(1, 0, 0, 'frd')).toEqual([0, -0, -1]);
    expect(toThreeCoords(0, 1, 0, 'frd')).toEqual([1, -0, -0]);
    expect(toThreeCoords(0, 0, 1, 'frd')).toEqual([0, -1, -0]);
  });

  it('parses real binary .msh files from dc5, twin_1104, and single_2205', () => {
    const dc5Buf = fs.readFileSync(path.join(MESHES_ROOT, 'dc5/carbon_matte.msh'));
    const dc5Geom = parseMujocoMesh(
      dc5Buf.buffer.slice(dc5Buf.byteOffset, dc5Buf.byteOffset + dc5Buf.byteLength),
      'flu',
      7.6,
    );
    expect(dc5Geom.getAttribute('position').count).toBeGreaterThan(1000);
    expect(dc5Geom.getAttribute('normal').count).toBe(dc5Geom.getAttribute('position').count);
    expect(dc5Geom.getAttribute('uv').count).toBe(dc5Geom.getAttribute('position').count);
    expect(dc5Geom.getIndex()!.count).toBeGreaterThan(1000);
    dc5Geom.computeBoundingBox();
    // Exact left/right symmetry about X = 0 in Three.js
    expect(Math.abs(dc5Geom.boundingBox!.min.x + dc5Geom.boundingBox!.max.x)).toBeLessThan(1e-3);

    const wingBuf = fs.readFileSync(path.join(MESHES_ROOT, 'twin_1104/tray.msh'));
    const wingGeom = parseMujocoMesh(
      wingBuf.buffer.slice(wingBuf.byteOffset, wingBuf.byteOffset + wingBuf.byteLength),
      'frd',
      10.5,
    );
    expect(wingGeom.getAttribute('position').count).toBeGreaterThan(1000);
    expect(wingGeom.getAttribute('normal').count).toBe(wingGeom.getAttribute('position').count);
  });

  it('loads AK Q5 Mk1 (dc5) with 4 pivoted rotors in firmware motor order', async () => {
    mockAssetFetch();
    const quadX = await loadCadAirframe(0, '/aerial-kit/');
    expect(quadX).not.toBeNull();
    expect(quadX!.label).toContain('AK Q5 Mk1');
    expect(quadX!.props).toHaveLength(4);
    expect(quadX!.spins).toEqual([-1, 1, 1, -1]);
    // Rear right (+X, +Z), front right (+X, -Z), rear left (-X, +Z), front left (-X, -Z)
    expect(quadX!.props[0]!.position.x).toBeGreaterThan(0);
    expect(quadX!.props[0]!.position.z).toBeGreaterThan(0);
    expect(quadX!.props[1]!.position.x).toBeGreaterThan(0);
    expect(quadX!.props[1]!.position.z).toBeLessThan(0);
    expect(quadX!.props[2]!.position.x).toBeLessThan(0);
    expect(quadX!.props[2]!.position.z).toBeGreaterThan(0);
    expect(quadX!.props[3]!.position.x).toBeLessThan(0);
    expect(quadX!.props[3]!.position.z).toBeLessThan(0);
    // Each rotor carries its translucent disc reference for spin-opacity animation
    for (const prop of quadX!.props) {
      expect(prop.userData.disc).toBeInstanceOf(THREE.Mesh);
    }

    const quad1234 = await loadCadAirframe(2, '/aerial-kit/');
    expect(quad1234).not.toBeNull();
    expect(quad1234!.spins).toEqual([-1, 1, -1, 1]);
    expect(quad1234!.props[0]!.position.x).toBeLessThan(0);
    expect(quad1234!.props[0]!.position.z).toBeLessThan(0);
  });

  it('loads AK W2 Mk1 (twin_1104) and AK W1 Mk1 (single_2205) with pusher props', async () => {
    mockAssetFetch();
    const twin = await loadCadAirframe(1, '/');
    expect(twin).not.toBeNull();
    expect(twin!.label).toContain('AK W2 Mk1');
    expect(twin!.props).toHaveLength(2);
    expect(twin!.spins).toEqual([1, -1]);
    expect(twin!.props[0]!.position.z).toBeGreaterThan(0); // pusher sits aft (+Z)

    const single = await loadCadAirframe(7, '/');
    expect(single).not.toBeNull();
    expect(single!.label).toContain('AK W1 Mk1');
    expect(single!.props).toHaveLength(1);
    expect(single!.spins).toEqual([1]);
    expect(single!.props[0]!.position.z).toBeGreaterThan(0);
  });

  it('returns null cleanly for procedural-only airframes or failed asset fetches', async () => {
    expect(cadTargetForAirframe(3)).toBeNull();
    expect(cadTargetForAirframe(4)).toBeNull();
    expect(cadTargetForAirframe(6)).toBeNull();

    vi.spyOn(globalThis, 'fetch').mockResolvedValue(new Response('nope', { status: 404 }));
    expect(await loadCadAirframe(0, '/')).toBeNull();
  });

  it('closes ImageBitmap textures on disposal and handles aborted or truncated mesh loads cleanly', async () => {
    const close = vi.fn();
    const tex = new THREE.Texture({ close } as unknown as ImageBitmap);
    const disposeSpy = vi.spyOn(tex, 'dispose');
    disposeTexture(tex);
    expect(close).toHaveBeenCalledTimes(1);
    expect(disposeSpy).toHaveBeenCalledTimes(1);

    mockAssetFetch();
    const abort = new AbortController();
    abort.abort();
    expect(await loadCadAirframe(1, '/', abort.signal)).toBeNull();

    vi.restoreAllMocks();
    vi.spyOn(globalThis, 'fetch').mockImplementation(async (input) => {
      const url = String(input);
      if (url.endsWith('manifest.json')) {
        return new Response(
          JSON.stringify({
            parts: [{ name: 'bad', body: 'frame', material: 'mat', faces: 1 }],
            materials: { mat: { rgba: [0.5, 0.5, 0.5, 1] } },
          }),
          { status: 200 },
        );
      }
      return new Response(new Uint8Array(8), { status: 200 });
    });
    expect(await loadCadAirframe(7, '/')).toBeNull();
  });
});
