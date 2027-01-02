import fs from 'node:fs';
import path from 'node:path';
import * as THREE from 'three';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { AK_Q5_MK1 } from '../src/airframes/specs';
import { loadCadQuadVisual, parseMujocoMesh, toThreeCoords } from '../src/render/cadWings';

const REPO_MESHES = path.resolve(__dirname, '../../../assets/meshes');

function readArrayBuffer(fullPath: string): ArrayBuffer {
  const buf = fs.readFileSync(fullPath);
  return buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
}

describe('Binary .msh CAD Loader', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it('parses real AK W2 Mk1 (twin_1104) and AK W1 Mk1 (single_2205) .msh binaries cleanly', () => {
    const twinGeom = parseMujocoMesh(readArrayBuffer(path.join(REPO_MESHES, 'twin_1104/canopy.msh')), 'frd', 1.0);
    expect(twinGeom.attributes.position!.count).toBeGreaterThan(100);
    expect(twinGeom.index!.count).toBeGreaterThan(300);

    const singleGeom = parseMujocoMesh(readArrayBuffer(path.join(REPO_MESHES, 'single_2205/frame.msh')), 'frd', 1.0);
    expect(singleGeom.attributes.position!.count).toBeGreaterThan(100);
    expect(singleGeom.index!.count).toBeGreaterThan(300);
  });

  it('matches AK_Q5_MK1 specs to dc5 manifest.json and parses all dc5 .msh parts in FLU frame', () => {
    const manifest = JSON.parse(fs.readFileSync(path.join(REPO_MESHES, 'dc5/manifest.json'), 'utf8'));

    expect(AK_Q5_MK1.cadBundle).toBe('dc5');
    expect(AK_Q5_MK1.massKg).toBe(manifest.mass_properties.total_mass_kg);
    expect(AK_Q5_MK1.inertiaKgM2).toEqual(manifest.mass_properties.inertia_kg_m2);
    expect(AK_Q5_MK1.propDiameterM).toBe(manifest.prop.diameter_m);
    expect(AK_Q5_MK1.cameraPosM).toEqual(manifest.camera.position_m);
    expect(AK_Q5_MK1.cameraUptiltDeg).toBe(manifest.camera.uptilt_deg);
    expect(AK_Q5_MK1.cameraFovDeg).toBe(manifest.camera.fov_v_deg);
    expect(AK_Q5_MK1.batteryCells).toBe(6);
    expect(AK_Q5_MK1.batteryCapacityMah).toBe(1300);

    expect(AK_Q5_MK1.rotors.map((r) => r.name)).toEqual(manifest.rotors.map((r: { name: string }) => r.name));
    for (let i = 0; i < manifest.rotors.length; i++) {
      expect(AK_Q5_MK1.rotors[i]!.positionM).toEqual(manifest.rotors[i].position_m);
      expect(AK_Q5_MK1.rotors[i]!.spin).toBe(manifest.rotors[i].spin === 'ccw' ? 1 : -1);
    }

    for (const part of manifest.parts as { name: string }[]) {
      const geom = parseMujocoMesh(readArrayBuffer(path.join(REPO_MESHES, `dc5/${part.name}.msh`)), 'flu', 1.0);
      expect(geom.attributes.position!.count).toBeGreaterThan(0);
      expect(geom.index!.count).toBeGreaterThan(0);
      geom.dispose();
    }
  });

  it('loads dc5 CAD visual with 4 centered rotors, independent rotor discs, and exact spins', async () => {
    const dc5Dir = path.join(REPO_MESHES, 'dc5');
    vi.stubGlobal(
      'fetch',
      vi.fn(async (input: RequestInfo | URL) => {
        const url = String(input);
        const file = path.basename(url);
        const full = path.join(dc5Dir, file);
        if (!fs.existsSync(full)) return new Response(null, { status: 404 });
        if (file.endsWith('.json')) {
          return new Response(fs.readFileSync(full, 'utf8'), {
            status: 200,
            headers: { 'Content-Type': 'application/json' },
          });
        }
        return new Response(readArrayBuffer(full), { status: 200 });
      }),
    );

    const visual = await loadCadQuadVisual(AK_Q5_MK1, '/');
    expect(visual.rotors).toHaveLength(4);
    expect(visual.rotorSpins).toEqual([-1, 1, 1, -1]);
    expect(visual.rotorDiscs).toHaveLength(4);

    const discMaterials = new Set<THREE.Material>();
    for (let i = 0; i < 4; i++) {
      const expectedHub = toThreeCoords(...AK_Q5_MK1.rotors[i]!.positionM, 'flu');
      expect(visual.rotors[i]!.position.x).toBeCloseTo(expectedHub[0], 5);
      expect(visual.rotors[i]!.position.y).toBeCloseTo(expectedHub[1], 5);
      expect(visual.rotors[i]!.position.z).toBeCloseTo(expectedHub[2], 5);

      const disc = visual.rotorDiscs[i];
      expect(disc).not.toBeNull();
      expect(disc!.material).toBeInstanceOf(THREE.MeshBasicMaterial);
      discMaterials.add(disc!.material as THREE.Material);
    }
    expect(discMaterials.size).toBe(4);
    visual.dispose();
  });

  it('falls back to procedural quad when dc5 fetch fails', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn(async () => {
        throw new Error('network unavailable');
      }),
    );

    const visual = await loadCadQuadVisual(AK_Q5_MK1, '/');
    expect(visual.rotors).toHaveLength(4);
    expect(visual.rotorSpins).toEqual([-1, 1, 1, -1]);
    expect(visual.rotorDiscs.every((d) => d !== null)).toBe(true);
    visual.dispose();
  });
});
