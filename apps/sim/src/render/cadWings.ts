import * as THREE from 'three';
import type { FixedWingSpec, MultirotorSpec } from '../airframes/specs';
import { buildProceduralQuadVisual } from './proceduralQuad';

export type MeshFrame = 'flu' | 'frd';

export interface VehicleVisual {
  readonly group: THREE.Group;
  readonly rotors: THREE.Object3D[];
  readonly rotorSpins: (1 | -1)[];
  readonly rotorDiscs: (THREE.Mesh | null)[];
  /** Fixed-wing articulated elevon pivots [left, right] rotating around local +X hinge axis. */
  readonly elevonPivots?: [THREE.Object3D | null, THREE.Object3D | null];
  dispose(): void;
}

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

const WING_BOUGHT: Readonly<Record<'twin_1104' | 'single_2205', WingBoughtSpec>> = {
  twin_1104: {
    motors: [
      [-0.090, -0.106, -0.036, -0.0065, 0.0068],
      [-0.090, -0.106, 0.036, -0.0065, 0.0068],
    ],
    props: [
      { pos: [-0.109, -0.036, -0.0065], spin: -1, radius: 0.0325 },
      { pos: [-0.109, 0.036, -0.0065], spin: 1, radius: 0.0325 },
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
 * followed by float32 vertices, normals, UVs, and int32 triangle indices).
 */
export function parseMujocoMesh(
  buffer: ArrayBuffer,
  frame: MeshFrame,
  scale = 1.0,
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

function disposeTexture(texture: THREE.Texture): void {
  const img = texture.image as { close?: () => void } | undefined;
  if (typeof img?.close === 'function') img.close();
  texture.dispose();
}

async function loadTexture(url: string, signal?: AbortSignal): Promise<THREE.Texture | null> {
  if (typeof createImageBitmap === 'undefined') return null;
  try {
    const resp = await fetch(url, { signal });
    if (!resp.ok) return null;
    const blob = await resp.blob();
    if (signal?.aborted) return null;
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
  } catch {
    return null;
  }
}

interface LoadedCadBundle {
  readonly manifest: CadManifest;
  readonly textures: Map<string, THREE.Texture>;
  readonly materials: Map<string, THREE.Material>;
  readonly buffers: Map<string, ArrayBuffer>;
}

async function fetchCadBundle(
  bundleName: string,
  baseUrl: string,
  signal?: AbortSignal,
): Promise<LoadedCadBundle | null> {
  const base = baseUrl.endsWith('/') ? baseUrl : `${baseUrl}/`;
  const dir = `${base}models/${bundleName}`;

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

  return { manifest, textures, materials, buffers };
}

function makeWingPusherProp(radius: number): { group: THREE.Group; disc: THREE.Mesh } {
  const prop = new THREE.Group();
  const disc = new THREE.Mesh(
    new THREE.CircleGeometry(radius, 32),
    new THREE.MeshBasicMaterial({
      color: 0x3eb8dc,
      transparent: true,
      opacity: 0.16,
      side: THREE.DoubleSide,
      depthWrite: false,
    }),
  );
  disc.rotation.x = -Math.PI / 2;
  prop.add(disc);

  const bladeMat = new THREE.MeshStandardMaterial({ color: 0x168fb8, roughness: 0.35, metalness: 0.25 });
  const blade = new THREE.Mesh(new THREE.BoxGeometry(radius * 2, radius * 0.05, radius * 0.19), bladeMat);
  prop.add(blade);
  const hub = new THREE.Mesh(
    new THREE.CylinderGeometry(radius * 0.14, radius * 0.14, radius * 0.16, 16),
    new THREE.MeshStandardMaterial({ color: 0x8e96a0, roughness: 0.3, metalness: 0.8 }),
  );
  prop.add(hub);
  // Local +Y faces aft (+Z in Three.js) so prop.rotateY() spins around pusher shaft.
  prop.rotation.x = Math.PI / 2;
  return { group: prop, disc };
}

/**
 * Create a hinge pivot Group aligned so rotating around its local +X axis
 * deflects the elevon trailing-edge-up for positive angle (radians).
 */
function makeElevonPivot(
  pInFrd: readonly [number, number, number],
  pOutFrd: readonly [number, number, number],
  side: 'left' | 'right',
): { pivot: THREE.Group; invMatrix: THREE.Matrix4 } {
  const a = new THREE.Vector3(...toThreeCoords(pInFrd[0], pInFrd[1], pInFrd[2], 'frd'));
  const b = new THREE.Vector3(...toThreeCoords(pOutFrd[0], pOutFrd[1], pOutFrd[2], 'frd'));
  const origin = a.clone().add(b).multiplyScalar(0.5);

  // Axis pointing from left-to-right across the wing (+X general direction)
  // so right-hand rotation around +X tilts trailing edge (+Z) upward (+Y)!
  const axisX = side === 'right' ? b.clone().sub(a).normalize() : a.clone().sub(b).normalize();
  const upHint = new THREE.Vector3(0, 1, 0);
  const axisZ = new THREE.Vector3().crossVectors(axisX, upHint).normalize();
  const axisY = new THREE.Vector3().crossVectors(axisZ, axisX).normalize();

  const basis = new THREE.Matrix4().makeBasis(axisX, axisY, axisZ);
  basis.setPosition(origin);

  const pivot = new THREE.Group();
  pivot.position.copy(origin);
  pivot.quaternion.setFromRotationMatrix(basis);

  const invMatrix = basis.clone().invert();
  return { pivot, invMatrix };
}

/** Build a fallback procedural flying wing if CAD `.msh` fetch is unavailable. */
export function buildFallbackWing(spec: FixedWingSpec): VehicleVisual {
  const group = new THREE.Group();
  const span = spec.wingspanM;
  const chord = spec.meanChordM;
  const bodyMat = new THREE.MeshStandardMaterial({ color: 0x3a4352, roughness: 0.45, metalness: 0.25 });
  const accentMat = new THREE.MeshStandardMaterial({ color: 0xed5417, roughness: 0.35, metalness: 0.2 });

  const wing = new THREE.Mesh(new THREE.BoxGeometry(span, 0.018, chord), bodyMat);
  group.add(wing);
  const fuse = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.032, chord * 1.4), accentMat);
  fuse.position.set(0, 0.005, -0.02);
  group.add(fuse);

  const rotors: THREE.Object3D[] = [];
  const rotorSpins: (1 | -1)[] = [];
  const rotorDiscs: (THREE.Mesh | null)[] = [];
  for (const m of spec.propulsion.motors) {
    const { group: prop, disc } = makeWingPusherProp(spec.id === 'ak_w2_mk1' ? 0.032 : 0.062);
    const p = toThreeCoords(m.positionM[0], m.positionM[1], m.positionM[2], 'frd');
    prop.position.set(p[0], p[1], p[2]);
    group.add(prop);
    rotors.push(prop);
    rotorSpins.push(m.spin);
    rotorDiscs.push(disc);
  }

  return {
    group,
    rotors,
    rotorSpins,
    rotorDiscs,
    elevonPivots: [null, null],
    dispose() {
      group.traverse((obj) => {
        if (obj instanceof THREE.Mesh) {
          obj.geometry.dispose();
          if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
          else obj.material.dispose();
        }
      });
    },
  };
}

/**
 * Loads the real CAD `.msh` quadrotor bundle (`dc5` for AK Q5 Mk1) using the
 * FLU -> Three.js convention, spinning the 4 rotor assemblies and rotor discs
 * cleanly around their hubs. Falls back to `buildProceduralQuadVisual` if fetch fails.
 */
export async function loadCadQuadVisual(
  spec: MultirotorSpec,
  baseUrl: string,
  signal?: AbortSignal,
): Promise<VehicleVisual> {
  const bundle = await fetchCadBundle(spec.cadBundle, baseUrl, signal);
  if (!bundle || !bundle.manifest.rotors) {
    if (bundle) {
      bundle.materials.forEach((m) => m.dispose());
      bundle.textures.forEach((t) => disposeTexture(t));
    }
    return buildProceduralQuadVisual(spec);
  }

  const { manifest, textures, materials, buffers } = bundle;
  const group = new THREE.Group();
  const extraMaterials: THREE.Material[] = [];

  const disposeBuilt = () => {
    group.traverse((obj) => {
      if (obj instanceof THREE.Mesh) obj.geometry.dispose();
    });
    extraMaterials.forEach((m) => m.dispose());
    materials.forEach((m) => m.dispose());
    textures.forEach((t) => disposeTexture(t));
  };

  try {
    const rotorMap = new Map<
      string,
      { group: THREE.Group; spin: 1 | -1; hubThree: [number, number, number]; disc: THREE.Mesh | null }
    >();
    for (const rotor of manifest.rotors!) {
      const hubThree = toThreeCoords(
        rotor.position_m[0],
        rotor.position_m[1],
        rotor.position_m[2],
        'flu',
      );
      const rGroup = new THREE.Group();
      rGroup.position.set(hubThree[0], hubThree[1], hubThree[2]);
      group.add(rGroup);
      rotorMap.set(`${rotor.name}_rotor`, {
        group: rGroup,
        spin: rotor.spin === 'ccw' ? 1 : -1,
        hubThree,
        disc: null,
      });
    }

    for (const part of manifest.parts) {
      const buf = buffers.get(part.name);
      if (!buf) continue;
      const baseMat = materials.get(part.material) ?? buildMaterial(undefined, textures);
      if (!materials.has(part.material)) extraMaterials.push(baseMat);

      const rotorEntry = rotorMap.get(part.body);
      if (rotorEntry) {
        const geom = parseMujocoMesh(buf, 'flu', 1.0, [
          -rotorEntry.hubThree[0],
          -rotorEntry.hubThree[1],
          -rotorEntry.hubThree[2],
        ]);
        const isDisc =
          part.material === 'rotor_disc' ||
          part.material === 'prop_disc' ||
          part.name.includes('rotor_disc') ||
          part.name.includes('prop_disc');
        // Clone disc material so each rotor modulates opacity from its own thrust output.
        const mat = isDisc ? baseMat.clone() : baseMat;
        if (isDisc) extraMaterials.push(mat);
        const mesh = new THREE.Mesh(geom, mat);
        mesh.castShadow = !isDisc;
        if (isDisc) rotorEntry.disc = mesh;
        rotorEntry.group.add(mesh);
      } else {
        const geom = parseMujocoMesh(buf, 'flu', 1.0);
        const mesh = new THREE.Mesh(geom, baseMat);
        mesh.castShadow = true;
        group.add(mesh);
      }
    }

    const rotors: THREE.Object3D[] = [];
    const rotorSpins: (1 | -1)[] = [];
    const rotorDiscs: (THREE.Mesh | null)[] = [];
    for (const rSpec of spec.rotors) {
      const entry = rotorMap.get(`${rSpec.name}_rotor`);
      if (entry) {
        rotors.push(entry.group);
        rotorSpins.push(entry.spin);
        rotorDiscs.push(entry.disc);
      }
    }

    if (rotors.length !== spec.rotors.length) {
      disposeBuilt();
      return buildProceduralQuadVisual(spec);
    }

    return {
      group,
      rotors,
      rotorSpins,
      rotorDiscs,
      dispose: disposeBuilt,
    };
  } catch {
    disposeBuilt();
    return buildProceduralQuadVisual(spec);
  }
}

/**
 * Loads the real CAD `.msh` flying-wing bundle (`twin_1104` for AK W2 Mk1,
 * `single_2205` for AK W1 Mk1) with articulated elevon hinges and spinning pusher props.
 */
export async function loadCadWingVisual(
  spec: FixedWingSpec,
  baseUrl: string,
  signal?: AbortSignal,
): Promise<VehicleVisual> {
  const bundle = await fetchCadBundle(spec.cadBundle, baseUrl, signal);
  if (!bundle) return buildFallbackWing(spec);

  const { manifest, textures, materials, buffers } = bundle;
  const group = new THREE.Group();
  const extraMaterials: THREE.Material[] = [];
  const disposeBuilt = () => {
    group.traverse((obj) => {
      if (obj instanceof THREE.Mesh) obj.geometry.dispose();
    });
    extraMaterials.forEach((m) => m.dispose());
    materials.forEach((m) => m.dispose());
    textures.forEach((t) => disposeTexture(t));
  };

  try {
    // Build swept elevon hinge pivots from YAML hinge_points_m
    const [rIn, rOut] = spec.elevons.rightHingePointsFrd;
    const lIn: [number, number, number] = [rIn[0], -rIn[1], rIn[2]];
    const lOut: [number, number, number] = [rOut[0], -rOut[1], rOut[2]];

    const rightHinge = makeElevonPivot(rIn, rOut, 'right');
    const leftHinge = makeElevonPivot(lIn, lOut, 'left');
    group.add(leftHinge.pivot, rightHinge.pivot);

    for (const part of manifest.parts) {
      const buf = buffers.get(part.name);
      if (!buf) continue;
      const mat = materials.get(part.material) ?? buildMaterial(undefined, textures);
      if (!materials.has(part.material)) extraMaterials.push(mat);
      const geom = parseMujocoMesh(buf, 'frd', 1.0);

      if (part.body === 'right_elevon') {
        geom.applyMatrix4(rightHinge.invMatrix);
        const mesh = new THREE.Mesh(geom, mat);
        mesh.castShadow = true;
        rightHinge.pivot.add(mesh);
      } else if (part.body === 'left_elevon') {
        geom.applyMatrix4(leftHinge.invMatrix);
        const mesh = new THREE.Mesh(geom, mat);
        mesh.castShadow = true;
        leftHinge.pivot.add(mesh);
      } else {
        const mesh = new THREE.Mesh(geom, mat);
        mesh.castShadow = true;
        group.add(mesh);
      }
    }

    // Attach bought motors, lens, and spinning pusher propellers
    const bought = WING_BOUGHT[spec.cadBundle];
    const motorMat = new THREE.MeshStandardMaterial({ color: 0x20242c, roughness: 0.45, metalness: 0.65 });
    const lensMat = new THREE.MeshStandardMaterial({ color: 0x090d14, roughness: 0.08, metalness: 0.9 });
    extraMaterials.push(motorMat, lensMat);

    for (const [x0, x1, y, z, r] of bought.motors) {
      const len = Math.abs(x0 - x1);
      const mid = toThreeCoords(0.5 * (x0 + x1), y, z, 'frd');
      const motor = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 18), motorMat);
      motor.rotation.x = Math.PI / 2;
      motor.position.set(mid[0], mid[1], mid[2]);
      group.add(motor);
    }

    const [lx0, lx1, ly, lz, lr] = bought.lens;
    const lensLen = Math.abs(lx1 - lx0);
    const lensMid = toThreeCoords(0.5 * (lx0 + lx1), ly, lz, 'frd');
    const barrel = new THREE.Mesh(new THREE.CylinderGeometry(lr, lr, lensLen, 18), motorMat);
    barrel.rotation.x = Math.PI / 2;
    barrel.position.set(lensMid[0], lensMid[1], lensMid[2]);
    const glassPos = toThreeCoords(lx1, ly, lz, 'frd');
    const glass = new THREE.Mesh(new THREE.SphereGeometry(lr * 0.66, 14, 10), lensMat);
    glass.scale.set(1, 1, 0.35);
    glass.position.set(glassPos[0], glassPos[1], glassPos[2]);
    group.add(barrel, glass);

    const rotors: THREE.Object3D[] = [];
    const rotorSpins: (1 | -1)[] = [];
    const rotorDiscs: (THREE.Mesh | null)[] = [];
    for (const p of bought.props) {
      const pos = toThreeCoords(p.pos[0], p.pos[1], p.pos[2], 'frd');
      const { group: prop, disc } = makeWingPusherProp(p.radius);
      prop.position.set(pos[0], pos[1], pos[2]);
      group.add(prop);
      rotors.push(prop);
      rotorSpins.push(p.spin);
      rotorDiscs.push(disc);
    }

    return {
      group,
      rotors,
      rotorSpins,
      rotorDiscs,
      elevonPivots: [leftHinge.pivot, rightHinge.pivot],
      dispose: disposeBuilt,
    };
  } catch {
    disposeBuilt();
    return buildFallbackWing(spec);
  }
}
