import fs from 'node:fs';
import path from 'node:path';
import { describe, expect, it } from 'vitest';
import { parseMujocoMesh } from '../src/render/cadWings';

const REPO_MESHES = path.resolve(__dirname, '../../../assets/meshes');

describe('Binary .msh CAD Wing Loader', () => {
  it('parses real AK W2 Mk1 (twin_1104) and AK W1 Mk1 (single_2205) .msh binaries cleanly', () => {
    const twinCanopy = fs.readFileSync(path.join(REPO_MESHES, 'twin_1104/canopy.msh'));
    const twinBuf = twinCanopy.buffer.slice(
      twinCanopy.byteOffset,
      twinCanopy.byteOffset + twinCanopy.byteLength,
    );
    const twinGeom = parseMujocoMesh(twinBuf, 'frd', 1.0);
    expect(twinGeom.attributes.position!.count).toBeGreaterThan(100);
    expect(twinGeom.index!.count).toBeGreaterThan(300);

    const singleFrame = fs.readFileSync(path.join(REPO_MESHES, 'single_2205/frame.msh'));
    const singleBuf = singleFrame.buffer.slice(
      singleFrame.byteOffset,
      singleFrame.byteOffset + singleFrame.byteLength,
    );
    const singleGeom = parseMujocoMesh(singleBuf, 'frd', 1.0);
    expect(singleGeom.attributes.position!.count).toBeGreaterThan(100);
    expect(singleGeom.index!.count).toBeGreaterThan(300);
  });
});
