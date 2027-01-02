import * as THREE from 'three';
import type { AirframeModel } from './airframes';

/**
 * Loads the repo's shared MuJoCo binary `.msh` CAD airframes (`AK Q5 Mk1`,
 * `AK W2 Mk1`, `AK W1 Mk1`) into Three.js for the Attitude view.
 *
 * Coordinate conversions into Three.js (`+X` right, `+Y` up, `-Z` nose):
 * - FLU (`dc5`: `+X` fwd, `+Y` left, `+Z` up)  -> `(-y, +z, -x)`  (det = +1)
 * - FRD (`twin_1104`, `single_2205`: `+X` fwd, `+Y` right, `+Z` down)
 *                                              -> `(+y, -z, -x)`  (det = +1)
 *
 * Both are proper right-handed rotations, so triangle winding and normals stay
 * outward without flipping faces.
 */

export type MeshFrame = 'flu' | 'frd';

interface ManifestPart {
  readonly name: string;
  readonly body: string;
  readonly material: string;
  readonly faces: number;
}

interface ManifestMaterial {
  readonly rgba: readonly [number, number, number, number];
  readonly specular?: number;
  readonly shininess?: number;
  readonly texture?: string;
}

interface ManifestRotor {
  readonly name: string;
  readonly position_m: readonly [number, number, number];
  readonly spin: 'cw' | 'ccw';
}

interface CadManifest {
  readonly parts: readonly ManifestPart[];
  readonly materials: Readonly<Record<string, ManifestMaterial>>;
  readonly textures?: readonly string[];
  readonly rotors?: readonly ManifestRotor[];
}

interface WingBoughtSpec {
  readonly motors: readonly (readonly [number, number, number, number, number])[];
  readonly props: readonly { readonly pos: readonly [number, number, number]; readonly spin: 1 | -1; readonly radius: number }[];
  readonly lens: readonly [number, number, number, number, number];
}

/** Bought-part positions in FRD metres, matching `examples/showcase/wings.py`. */
const WING_BOUGHT: Readonly<Record<'twin_1104' | 'single_2205', WingBoughtSpec>> = {
  twin_1104: {
    motors: [
      [-0.090, -0.106, -0.036, -0.0065, 0.0068],
      [-0.090, -0.106, 0.036, -0.0065, 0.0068],
    ],
    props: [
      { pos: [-0.109, -0.036, -0.0065], spin: 1, radius: 0.0325 },
      { pos: [-0.109, 0.036, -0.0065], spin: -1, radius: 0.0325 },
    ],
    lens: [0.1425, 0.1475, 0.0, -0.003, 0.0062],
  },
  single_2205: {
    motors: [[-0.066, -0.086, 0.0, -0.0084, 0.0139]],
    props: [{ pos: [-0.091, 0.0, -0.0084], spin: 1, radius: 0.0648 }],
    lens: [0.1775, 0.1835, 0.0, -0.005, 0.0085],
  },
};

export function toThreeCoords(x: number, y: number, z: number, frame: MeshFrame): [number, number, number] {
  return frame === 'flu' ? [-y, z, -x] : [y, -z, -x];
}

/**
 * Parses a MuJoCo binary `.msh` buffer (`<4i` header `nv, nn, nuv, nf`,
 * followed by float32 vertices, normals, UVs, and int32 triangle indices) into
 * a right-handed Three.js `BufferGeometry`.
 */
export function parseMujocoMesh(
  buffer: ArrayBuffer,
  frame: MeshFrame,
  scale: number,
  offsetThree?: readonly [number, number, number],
): THREE.BufferGeometry {
  if (buffer.byteLength < 16) {
    throw new Error(`mesh buffer too small (${buffer.byteLength} bytes)`);
  }
  const view = new DataView(buffer);
  const nv = view.getInt32(0, true);
  const nn = view.getInt32(4, true);
  const nuv = view.getInt32(8, true);
  const nf = view.getInt32(12, true);
  if (nv < 0 || nn < 0 || nuv < 0 || nf < 0) {
    throw new Error(`invalid mesh header (${nv}, ${nn}, ${nuv}, ${nf})`);
  }
  const expected = 16 + nv * 12 + nn * 12 + nuv * 8 + nf * 12;
  if (buffer.byteLength !== expected) {
    throw new Error(`mesh byte length ${buffer.byteLength} does not match header (${expected})`);
  }

  let off = 16;
  const rawPos = new Float32Array(buffer, off, nv * 3);
  off += nv * 12;
  const rawNorm = nn > 0 ? new Float32Array(buffer, off, nn * 3) : null;
  off += nn * 12;
  const rawUv = nuv > 0 ? new Float32Array(buffer, off, nuv * 2) : null;
  off += nuv * 8;
  const rawFace = new Int32Array(buffer, off, nf * 3);

  const ox = offsetThree ? offsetThree[0] : 0;
  const oy = offsetThree ? offsetThree[1] : 0;
  const oz = offsetThree ? offsetThree[2] : 0;

  const pos = new Float32Array(nv * 3);
  for (let i = 0; i < nv; i++) {
    const [tx, ty, tz] = toThreeCoords(rawPos[i * 3]!, rawPos[i * 3 + 1]!, rawPos[i * 3 + 2]!, frame);
    pos[i * 3] = tx * scale + ox;
    pos[i * 3 + 1] = ty * scale + oy;
    pos[i * 3 + 2] = tz * scale + oz;
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(pos, 3));

  if (rawNorm !== null && nn === nv) {
    const norm = new Float32Array(nn * 3);
    for (let i = 0; i < nn; i++) {
      const [nx, ny, nz] = toThreeCoords(rawNorm[i * 3]!, rawNorm[i * 3 + 1]!, rawNorm[i * 3 + 2]!, frame);
      norm[i * 3] = nx;
      norm[i * 3 + 1] = ny;
      norm[i * 3 + 2] = nz;
    }
    geometry.setAttribute('normal', new THREE.BufferAttribute(norm, 3));
  }

  if (rawUv !== null && nuv === nv) {
    geometry.setAttribute('uv', new THREE.BufferAttribute(new Float32Array(rawUv), 2));
  }

  const indices = new Uint32Array(nf * 3);
  for (let i = 0; i < nf * 3; i++) indices[i] = rawFace[i]! >>> 0;
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));

  if (rawNorm === null || nn !== nv) {
    geometry.computeVertexNormals();
  }
  return geometry;
}

function buildMaterial(def: ManifestMaterial | undefined, textures: Map<string, THREE.Texture>): THREE.Material {
  const rgba = def?.rgba ?? [0.6, 0.65, 0.7, 1.0];
  const color = new THREE.Color().setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace);
  const opacity = rgba[3];
  const transparent = opacity < 0.99;

  if (transparent && opacity <= 0.25) {
    return new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
  }

  const specular = def?.specular ?? 0.35;
  const shininess = def?.shininess ?? 0.4;
  const roughness = Math.min(0.95, Math.max(0.14, 0.92 - 0.65 * shininess));
  const metalness = Math.min(0.85, Math.max(0.05, specular * 0.75));
  const map = def?.texture ? textures.get(def.texture) : undefined;

  return new THREE.MeshStandardMaterial({
    color: map ? 0xffffff : color,
    map: map ?? null,
    roughness,
    metalness,
    transparent,
    opacity,
    side: transparent ? THREE.DoubleSide : THREE.FrontSide,
  });
}

export function disposeTexture(texture: THREE.Texture): void {
  const img = texture.image as { close?: () => void } | undefined;
  if (typeof img?.close === 'function') img.close();
  texture.dispose();
}

async function loadTexture(url: string, signal?: AbortSignal): Promise<THREE.Texture | null> {
  if (typeof createImageBitmap === 'undefined' && typeof Image === 'undefined') return null;
  try {
    const resp = await fetch(url, { signal });
    if (!resp.ok) return null;
    const blob = await resp.blob();
    if (signal?.aborted) return null;
    if (typeof createImageBitmap === 'function') {
      const bitmap = await createImageBitmap(blob);
      if (signal?.aborted) {
        bitmap.close();
        return null;
      }
      const tex = new THREE.Texture(bitmap);
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.wrapS = THREE.RepeatWrapping;
      tex.wrapT = THREE.RepeatWrapping;
      tex.needsUpdate = true;
      return tex;
    }
    return null;
  } catch {
    return null;
  }
}

function makeWingPusherProp(radius: number): THREE.Group {
  const prop = new THREE.Group();
  const disc = new THREE.Mesh(
    new THREE.CircleGeometry(radius, 36),
    new THREE.MeshBasicMaterial({
      color: 0x3eb8dc,
      transparent: true,
      opacity: 0.14,
      side: THREE.DoubleSide,
      depthWrite: false,
    }),
  );
  disc.rotation.x = -Math.PI / 2;
  prop.add(disc);
  prop.userData.disc = disc;

  const bladeMat = new THREE.MeshStandardMaterial({ color: 0x168fb8, roughness: 0.35, metalness: 0.25 });
  const blade = new THREE.Mesh(new THREE.BoxGeometry(radius * 2, radius * 0.05, radius * 0.19), bladeMat);
  prop.add(blade);
  const hub = new THREE.Mesh(
    new THREE.CylinderGeometry(radius * 0.14, radius * 0.14, radius * 0.14, 16),
    new THREE.MeshStandardMaterial({ color: 0x8e96a0, roughness: 0.3, metalness: 0.8 }),
  );
  prop.add(hub);
  // Rotate so local +Y faces aft (+Z in Three.js), letting prop.rotateY() spin around the pusher shaft.
  prop.rotation.x = Math.PI / 2;
  return prop;
}

function attachWingBoughtParts(
  group: THREE.Group,
  bundle: 'twin_1104' | 'single_2205',
  scale: number,
): { props: THREE.Object3D[]; spins: (1 | -1)[] } {
  const bought = WING_BOUGHT[bundle];
  const motorMat = new THREE.MeshStandardMaterial({ color: 0x20242c, roughness: 0.45, metalness: 0.65 });
  const lensMat = new THREE.MeshStandardMaterial({ color: 0x090d14, roughness: 0.08, metalness: 0.9 });

  for (const [x0, x1, y, z, r] of bought.motors) {
    const len = Math.abs(x0 - x1) * scale;
    const mid = toThreeCoords(0.5 * (x0 + x1), y, z, 'frd');
    const motor = new THREE.Mesh(new THREE.CylinderGeometry(r * scale, r * scale, len, 20), motorMat);
    motor.rotation.x = Math.PI / 2;
    motor.position.set(mid[0] * scale, mid[1] * scale, mid[2] * scale);
    group.add(motor);
  }

  const [lx0, lx1, ly, lz, lr] = bought.lens;
  const lensLen = Math.abs(lx1 - lx0) * scale;
  const lensMid = toThreeCoords(0.5 * (lx0 + lx1), ly, lz, 'frd');
  const barrel = new THREE.Mesh(new THREE.CylinderGeometry(lr * scale, lr * scale, lensLen, 20), motorMat);
  barrel.rotation.x = Math.PI / 2;
  barrel.position.set(lensMid[0] * scale, lensMid[1] * scale, lensMid[2] * scale);
  const glassPos = toThreeCoords(lx1, ly, lz, 'frd');
  const glass = new THREE.Mesh(new THREE.SphereGeometry(lr * 0.66 * scale, 16, 12), lensMat);
  glass.scale.set(1, 1, 0.35);
  glass.position.set(glassPos[0] * scale, glassPos[1] * scale, glassPos[2] * scale);
  group.add(barrel, glass);

  const props: THREE.Object3D[] = [];
  const spins: (1 | -1)[] = [];
  for (const p of bought.props) {
    const pos = toThreeCoords(p.pos[0], p.pos[1], p.pos[2], 'frd');
    const prop = makeWingPusherProp(p.radius * scale);
    prop.position.set(pos[0] * scale, pos[1] * scale, pos[2] * scale);
    group.add(prop);
    props.push(prop);
    spins.push(p.spin);
  }
  return { props, spins };
}

export interface CadTarget {
  readonly bundle: 'dc5' | 'twin_1104' | 'single_2205';
  readonly frame: MeshFrame;
  readonly scale: number;
  readonly label: string;
  /** For quadrotors: rotor names in the airframe's firmware motor order. */
  readonly rotorOrder?: readonly string[];
}

export function cadTargetForAirframe(airframe: number | null): CadTarget | null {
  switch (airframe) {
    case 0:
    case null:
      return {
        bundle: 'dc5',
        frame: 'flu',
        scale: 7.6,
        label: 'AK Q5 Mk1 (Quad X)',
        rotorOrder: ['rear_right', 'front_right', 'rear_left', 'front_left'],
      };
    case 2:
      return {
        bundle: 'dc5',
        frame: 'flu',
        scale: 7.6,
        label: 'AK Q5 Mk1 (Quad X 1234)',
        rotorOrder: ['front_left', 'front_right', 'rear_right', 'rear_left'],
      };
    case 1:
      return {
        bundle: 'twin_1104',
        frame: 'frd',
        scale: 10.5,
        label: 'AK W2 Mk1 (Flying wing)',
      };
    case 7:
      return {
        bundle: 'single_2205',
        frame: 'frd',
        scale: 6.4,
        label: 'AK W1 Mk1 (Flying wing, single motor)',
      };
    default:
      return null;
  }
}

/**
 * Asynchronously fetches and builds the real CAD airframe model for `airframe`,
 * or returns `null` when that airframe uses a procedural fallback or assets are unavailable.
 */
export async function loadCadAirframe(
  airframe: number | null,
  baseUrl: string,
  signal?: AbortSignal,
): Promise<AirframeModel | null> {
  const target = cadTargetForAirframe(airframe);
  if (target === null) return null;

  const base = baseUrl.endsWith('/') ? baseUrl : `${baseUrl}/`;
  const dir = `${base}models/${target.bundle}`;

  let manifest: CadManifest;
  try {
    const resp = await fetch(`${dir}/manifest.json`, { signal });
    if (!resp.ok) return null;
    manifest = (await resp.json()) as CadManifest;
  } catch {
    return null;
  }
  if (signal?.aborted) return null;

  const textures = new Map<string, THREE.Texture>();
  const texNames = manifest.textures ?? [];
  await Promise.all(
    texNames.map(async (name) => {
      const tex = await loadTexture(`${dir}/${name}.png`, signal);
      if (tex !== null) textures.set(name, tex);
    }),
  );
  if (signal?.aborted) {
    textures.forEach((t) => disposeTexture(t));
    return null;
  }

  const materials = new Map<string, THREE.Material>();
  for (const [name, def] of Object.entries(manifest.materials)) {
    materials.set(name, buildMaterial(def, textures));
  }

  const buffers = new Map<string, ArrayBuffer>();
  try {
    await Promise.all(
      manifest.parts.map(async (part) => {
        const resp = await fetch(`${dir}/${part.name}.msh`, { signal });
        if (!resp.ok) throw new Error(`missing mesh ${part.name}.msh`);
        buffers.set(part.name, await resp.arrayBuffer());
      }),
    );
  } catch {
    materials.forEach((m) => m.dispose());
    textures.forEach((t) => disposeTexture(t));
    return null;
  }
  if (signal?.aborted) {
    materials.forEach((m) => m.dispose());
    textures.forEach((t) => disposeTexture(t));
    return null;
  }

  const group = new THREE.Group();
  const disposeBuilt = () => {
    group.traverse((obj) => {
      (obj as THREE.Mesh).geometry?.dispose();
    });
    materials.forEach((m) => m.dispose());
    textures.forEach((t) => disposeTexture(t));
  };

  try {
    if (target.bundle === 'dc5' && manifest.rotors && target.rotorOrder) {
      const rotorMap = new Map<string, { group: THREE.Group; spin: 1 | -1; hubThree: [number, number, number] }>();
      for (const rotor of manifest.rotors) {
        const [hx, hy, hz] = toThreeCoords(
          rotor.position_m[0],
          rotor.position_m[1],
          rotor.position_m[2],
          target.frame,
        );
        const hubThree: [number, number, number] = [hx * target.scale, hy * target.scale, hz * target.scale];
        const rGroup = new THREE.Group();
        rGroup.position.set(hubThree[0], hubThree[1], hubThree[2]);
        group.add(rGroup);
        rotorMap.set(`${rotor.name}_rotor`, {
          group: rGroup,
          spin: rotor.spin === 'ccw' ? 1 : -1,
          hubThree,
        });
      }

      for (const part of manifest.parts) {
        const buf = buffers.get(part.name);
        if (!buf) continue;
        const mat = materials.get(part.material) ?? buildMaterial(undefined, textures);
        const rotorEntry = rotorMap.get(part.body);
        if (rotorEntry) {
          const geom = parseMujocoMesh(buf, target.frame, target.scale, [
            -rotorEntry.hubThree[0],
            -rotorEntry.hubThree[1],
            -rotorEntry.hubThree[2],
          ]);
          const mesh = new THREE.Mesh(geom, mat);
          if (
            part.material === 'rotor_disc' ||
            part.material === 'prop_disc' ||
            part.name.includes('rotor_disc') ||
            part.name.includes('prop_disc')
          ) {
            rotorEntry.group.userData.disc = mesh;
          }
          rotorEntry.group.add(mesh);
        } else {
          const geom = parseMujocoMesh(buf, target.frame, target.scale);
          group.add(new THREE.Mesh(geom, mat));
        }
      }

      const props: THREE.Object3D[] = [];
      const spins: (1 | -1)[] = [];
      for (const rName of target.rotorOrder) {
        const entry = rotorMap.get(`${rName}_rotor`);
        if (entry) {
          props.push(entry.group);
          spins.push(entry.spin);
        }
      }
      return { group, props, spins, label: target.label };
    }

    // Fixed-wing CAD bundles (`twin_1104`, `single_2205`)
    for (const part of manifest.parts) {
      const buf = buffers.get(part.name);
      if (!buf) continue;
      const mat = materials.get(part.material) ?? buildMaterial(undefined, textures);
      const geom = parseMujocoMesh(buf, target.frame, target.scale);
      group.add(new THREE.Mesh(geom, mat));
    }

    const { props, spins } = attachWingBoughtParts(
      group,
      target.bundle as 'twin_1104' | 'single_2205',
      target.scale,
    );
    return { group, props, spins, label: target.label };
  } catch {
    disposeBuilt();
    return null;
  }
}
