import * as THREE from 'three';
import { Sky } from 'three/examples/jsm/objects/Sky.js';
import { enuToThree, type Vec3 } from '../math/vec3';
import type { GateSpec, Obstacle } from '../planner/types';

export type SceneId = 'open_world';

export const WORLD_HALF_EXTENT = 300; // 600 m x 600 m open map
export const WATER_LEVEL_M = 1.1;

/**
 * Deterministic 2D value-noise + ridged FBM for crisp natural alpine mountains,
 * shared identically between physics terrain collision, A* elevation clearance,
 * and the Three.js heightfield mesh.
 */
function hash2(ix: number, iy: number): number {
  let n = (ix * 374761393 + iy * 668265263) | 0;
  n = (n ^ (n >> 13)) * 1274126177;
  return ((n ^ (n >> 16)) >>> 0) / 4294967295;
}

function smoothNoise(x: number, y: number): number {
  const ix = Math.floor(x);
  const iy = Math.floor(y);
  const fx = x - ix;
  const fy = y - iy;
  const ux = fx * fx * (3 - 2 * fx);
  const uy = fy * fy * (3 - 2 * fy);
  const a = hash2(ix, iy);
  const b = hash2(ix + 1, iy);
  const c = hash2(ix, iy + 1);
  const d = hash2(ix + 1, iy + 1);
  return a + (b - a) * ux + (c - a) * uy + (a - b - c + d) * ux * uy;
}

function ridgedFbm(x: number, y: number): number {
  let sum = 0;
  let amp = 0.55;
  let freq = 1.0;
  let norm = 0;
  for (let i = 0; i < 4; i++) {
    const n = smoothNoise(x * freq, y * freq);
    const r = 1 - Math.abs(2 * n - 1);
    sum += r * r * amp;
    norm += amp;
    freq *= 2.08;
    amp *= 0.48;
  }
  return sum / norm;
}

/**
 * Unified 600 m x 600 m Alpine Airfield & Canyon heightfield (world ENU metres):
 * - Center/South-West (`x in [-55..55], y in [-55..45]`): flat airfield & FPV race park (`z = 2.6 m`)
 * - East (`x in [65..175], y in [-45..65]`): sunken turquoise glacial canyon lake (`z < 1.1 m`)
 * - North & Outer Ring: sharp ridged alpine mountain peaks rising up to `~78 m`
 */
export function terrainHeightAt(_scene: SceneId | string, xEnu: number, yEnu: number): number {
  // Smooth blend mask: 0 inside airfield plateau, 1 outside
  const dAirfield = Math.hypot((xEnu + 6) / 68, (yEnu + 8) / 58);
  const airfieldFlat = 1 - smoothstep(0.72, 1.32, dAirfield);

  // Glacial canyon lake basin to the east-northeast
  const dLake = Math.hypot((xEnu - 112) / 58, (yEnu - 18) / 54);
  const lakeDip = (1 - smoothstep(0.35, 1.25, dLake)) * 7.8;

  // Obstacle yard flat pad to the northwest (`x ~ -78, y ~ 54`)
  const dYard = Math.hypot((xEnu + 78) / 38, (yEnu - 54) / 34);
  const yardFlat = 1 - smoothstep(0.6, 1.2, dYard);

  // Mountain ring rising smoothly away from the valley floor
  const rValley = Math.hypot((xEnu - 25) / 145, (yEnu - 5) / 130);
  const mountainEnvelope = smoothstep(0.72, 1.95, rValley);
  const northRidge = Math.exp(-((yEnu - 155) ** 2) / (68 * 68)) * (0.65 + 0.35 * Math.cos(xEnu * 0.018));
  const southRidge = Math.exp(-((yEnu + 165) ** 2) / (72 * 72)) * (0.6 + 0.4 * Math.sin(xEnu * 0.02));
  const eastPeak = Math.exp(-((xEnu - 220) ** 2 + (yEnu - 30) ** 2) / (85 * 85));
  const westPeak = Math.exp(-((xEnu + 205) ** 2 + (yEnu - 10) ** 2) / (80 * 80));

  const ridgeNoise = ridgedFbm(xEnu * 0.013 + 7.3, yEnu * 0.013 - 4.1);
  const detail = (smoothNoise(xEnu * 0.045, yEnu * 0.045) - 0.5) * 3.8;

  let h =
    3.6 +
    (mountainEnvelope * 42 + northRidge * 38 + southRidge * 30 + eastPeak * 44 + westPeak * 36) *
      (0.45 + 0.95 * ridgeNoise) +
    detail * (0.25 + 0.75 * mountainEnvelope) -
    lakeDip;

  // Blend cleanly onto flat airfield & obstacle yard elevations
  h = h * (1 - airfieldFlat) + 2.6 * airfieldFlat;
  h = h * (1 - yardFlat) + 4.0 * yardFlat;

  return Math.max(0.2, h);
}

function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

export interface WorldLandmarkZone {
  readonly id: string;
  readonly label: string;
  readonly focusEnu: Vec3;
  readonly spawnEnu: Vec3;
  readonly spawnYawRad: number;
}

export const WORLD_ZONES: readonly WorldLandmarkZone[] = [
  {
    id: 'airfield',
    label: 'Airfield & Race Park',
    focusEnu: [0, -6, 4],
    spawnEnu: [0, -24, 5.2],
    spawnYawRad: 0.45,
  },
  {
    id: 'obstacle_yard',
    label: 'Obstacle Yard',
    focusEnu: [-78, 54, 6],
    spawnEnu: [-52, 34, 6.5],
    spawnYawRad: 2.35,
  },
  {
    id: 'canyon_lake',
    label: 'Glacial Lake',
    focusEnu: [112, 18, 12],
    spawnEnu: [68, -16, 18],
    spawnYawRad: 0.65,
  },
  {
    id: 'alpine_peaks',
    label: 'North Ridge',
    focusEnu: [18, 120, 32],
    spawnEnu: [-25, 76, 36],
    spawnYawRad: 0.4,
  },
];

/**
 * Static 3D solid landmarks on the 600 m open map (hangars, control tower, radio masts,
 * concrete pillars in the obstacle yard, and cliff-side wind turbines).
 * Shared identically by the 3D renderer, A* planner, and MPPI SDF obstacle avoidance!
 */
export const STATIC_WORLD_OBSTACLES: readonly Obstacle[] = [
  // Airfield Hangars & Control Tower (west side of runway)
  {
    id: 'lm-hangar-1',
    kind: 'box',
    center: [-34, -22, 6.6],
    halfSize: [8.5, 6.0, 4.2],
    label: 'Main Hangar',
    isLandmark: true,
  },
  {
    id: 'lm-hangar-2',
    kind: 'box',
    center: [-34, -4, 5.8],
    halfSize: [7.0, 5.2, 3.4],
    label: 'Drone Lab Hangar',
    isLandmark: true,
  },
  {
    id: 'lm-tower',
    kind: 'box',
    center: [-28, 14, 10.6],
    halfSize: [3.2, 3.2, 8.2],
    label: 'Airfield ATC Tower',
    isLandmark: true,
  },
  // Radio Relay Masts
  {
    id: 'lm-mast-east',
    kind: 'cylinder',
    centerXy: [56, -24],
    radius: 1.2,
    zMin: 2.0,
    zMax: 24.0,
    label: 'East Telemetry Mast',
    isLandmark: true,
  },
  {
    id: 'lm-mast-north',
    kind: 'cylinder',
    centerXy: [12, 68],
    radius: 1.4,
    zMin: 3.0,
    zMax: 28.0,
    label: 'North Ridge Relay',
    isLandmark: true,
  },
  // Northwest Obstacle Yard (industrial pillars, blocks & maze walls for A* / MPPI testing!)
  {
    id: 'lm-yard-b1',
    kind: 'box',
    center: [-72, 46, 9.5],
    halfSize: [4.2, 3.5, 5.8],
    label: 'Yard Block A',
    isLandmark: true,
  },
  {
    id: 'lm-yard-b2',
    kind: 'box',
    center: [-86, 56, 11.0],
    halfSize: [3.6, 5.5, 7.2],
    label: 'Yard Block B',
    isLandmark: true,
  },
  {
    id: 'lm-yard-b3',
    kind: 'box',
    center: [-68, 64, 8.5],
    halfSize: [5.5, 2.8, 4.8],
    label: 'Yard Wall C',
    isLandmark: true,
  },
  {
    id: 'lm-yard-p1',
    kind: 'cylinder',
    centerXy: [-79, 52],
    radius: 1.8,
    zMin: 3.5,
    zMax: 18.0,
    label: 'Yard Silo 1',
    isLandmark: true,
  },
  {
    id: 'lm-yard-p2',
    kind: 'cylinder',
    centerXy: [-92, 44],
    radius: 2.0,
    zMin: 3.5,
    zMax: 16.0,
    label: 'Yard Silo 2',
    isLandmark: true,
  },
  // Canyon island spire in the glacial lake
  {
    id: 'lm-lake-spire',
    kind: 'cylinder',
    centerXy: [112, 18],
    radius: 4.5,
    zMin: 0.0,
    zMax: 22.0,
    label: 'Lake Island Spire',
    isLandmark: true,
  },
];

export interface BuiltSceneEnvironment {
  readonly root: THREE.Group;
  readonly gateMeshes: Map<string, THREE.Mesh>;
  setActiveGate(gateId: string | null): void;
  update(tSec: number, windSpeed: number, windDirDeg: number): void;
  dispose(): void;
}

/** Generate high-contrast procedural ground detail texture (subtle organic micro-grain). */
function createDetailNoiseTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  const img = ctx.createImageData(size, size);
  let seed = 0x55a12f;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < size * size; i++) {
    const v = Math.floor(215 + (rand() - 0.5) * 44);
    img.data[i * 4 + 0] = v;
    img.data[i * 4 + 1] = v;
    img.data[i * 4 + 2] = v;
    img.data[i * 4 + 3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(38, 38);
  return tex;
}

/** Generate crisp asphalt runway texture with threshold stripes and centerline dashes. */
function createRunwayTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 1024;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  ctx.fillStyle = '#252a32';
  ctx.fillRect(0, 0, 256, 1024);

  // Subtle asphalt grain
  ctx.fillStyle = 'rgba(255,255,255,0.035)';
  for (let i = 0; i < 1800; i++) {
    ctx.fillRect(((i * 73) % 256), ((i * 197) % 1024), 2, 2);
  }

  // Side edge lines
  ctx.fillStyle = '#e2e8f0';
  ctx.fillRect(14, 0, 6, 1024);
  ctx.fillRect(236, 0, 6, 1024);

  // Dashed centerline
  for (let y = 96; y < 928; y += 64) {
    ctx.fillRect(124, y, 8, 36);
  }

  // Threshold piano-key markings at both ends
  for (const yBase of [22, 956]) {
    for (let x = 34; x <= 206; x += 24) {
      if (Math.abs(x - 120) < 16) continue;
      ctx.fillRect(x, yBase, 12, 46);
    }
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

/** Generate numbered banner texture for FPV race gates ("01", "02", ...). */
function createGateNumberTexture(num: number): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  ctx.fillStyle = '#0f172a';
  ctx.fillRect(0, 0, 256, 64);
  ctx.fillStyle = '#f97316';
  ctx.fillRect(0, 0, 20, 64);
  ctx.fillRect(236, 0, 20, 64);
  ctx.fillStyle = '#f8fafc';
  ctx.font = 'bold 34px ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(`GATE ${String(num).padStart(2, '0')}`, 128, 34);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

/** Build the unified 600 m x 600 m Open World Alpine Airfield, Obstacle Yard, Lake & Peaks. */
export function buildSceneEnvironment(
  _sceneId: SceneId,
  gates: readonly GateSpec[],
  darkMode: boolean,
): BuiltSceneEnvironment {
  const root = new THREE.Group();
  const gateMeshes = new Map<string, THREE.Mesh>();
  const disposableTextures: THREE.Texture[] = [];

  // 1. Physical Rayleigh/Mie Atmospheric Sky Shader (sun high & warm for crisp shadows)
  const sky = new Sky();
  sky.scale.setScalar(1200);
  const skyUniforms = sky.material.uniforms;
  skyUniforms.turbidity!.value = darkMode ? 4.2 : 2.8;
  skyUniforms.rayleigh!.value = darkMode ? 2.1 : 1.5;
  skyUniforms.mieCoefficient!.value = 0.004;
  skyUniforms.mieDirectionalG!.value = 0.82;
  const sunVec = new THREE.Vector3();
  const phi = THREE.MathUtils.degToRad(90 - (darkMode ? 26 : 38)); // Golden-afternoon / bright daylight sun elevation
  const theta = THREE.MathUtils.degToRad(138);
  sunVec.setFromSphericalCoords(1, phi, theta);
  skyUniforms.sunPosition!.value.copy(sunVec);
  root.add(sky);

  // Soft distant cloud deck
  const cloudMat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.96,
    metalness: 0.0,
    transparent: true,
    opacity: 0.72,
  });
  const puffGeo = new THREE.DodecahedronGeometry(1, 1);
  let cSeed = 0x71bb23;
  const cRand = () => {
    cSeed = (cSeed * 1664525 + 1013904223) >>> 0;
    return cSeed / 4294967296;
  };
  for (let i = 0; i < 18; i++) {
    const cg = new THREE.Group();
    const ang = (i / 18) * Math.PI * 2 + cRand() * 0.35;
    const dist = 175 + cRand() * 190;
    cg.position.set(Math.cos(ang) * dist, 108 + cRand() * 34, Math.sin(ang) * dist);
    const puffs = 3 + Math.floor(cRand() * 3);
    for (let p = 0; p < puffs; p++) {
      const m = new THREE.Mesh(puffGeo, cloudMat);
      m.scale.set(14 + cRand() * 14, 3.8 + cRand() * 3.5, 9 + cRand() * 10);
      m.position.set((p - puffs * 0.5) * 9, (cRand() - 0.5) * 2.5, (cRand() - 0.5) * 6);
      cg.add(m);
    }
    root.add(cg);
  }

  // 2. 600 m x 600 m High-Resolution Terrain Heightfield with slope-aware biome shading
  const size = WORLD_HALF_EXTENT * 2;
  const segs = 160;
  const geo = new THREE.PlaneGeometry(size, size, segs, segs);
  geo.rotateX(-Math.PI / 2);
  const posAttr = geo.attributes.position!;
  const colAttr = new Float32Array(posAttr.count * 3);

  for (let i = 0; i < posAttr.count; i++) {
    const tx = posAttr.getX(i);
    const tz = posAttr.getZ(i);
    const h = terrainHeightAt('open_world', tx, -tz);
    posAttr.setY(i, h);
  }
  geo.computeVertexNormals();
  const normAttr = geo.attributes.normal!;

  const shoreCol = new THREE.Color(0x9b9282);
  const turfCol = new THREE.Color(0x456e43);
  const meadowCol = new THREE.Color(0x3a613b);
  const forestCol = new THREE.Color(0x284730);
  const cliffRock = new THREE.Color(0x5b6169);
  const highRock = new THREE.Color(0x767e88);
  const snowCol = new THREE.Color(0xeef4fa);
  const yardCol = new THREE.Color(0x5f646b);
  const tmpCol = new THREE.Color();

  for (let i = 0; i < posAttr.count; i++) {
    const tx = posAttr.getX(i);
    const h = posAttr.getY(i);
    const tz = posAttr.getZ(i);
    const xEnu = tx;
    const yEnu = -tz;
    const ny = normAttr.getY(i); // 1 = flat, < 0.78 = steep cliff
    const steepness = 1 - ny;

    const dYard = Math.hypot((xEnu + 78) / 34, (yEnu - 54) / 30);
    if (dYard < 0.92) {
      tmpCol.copy(yardCol);
    } else if (h < WATER_LEVEL_M + 1.0) {
      tmpCol.copy(shoreCol);
    } else if (h < 5.0 && Math.hypot(xEnu + 6, yEnu + 8) < 62) {
      // Airfield grass stripes
      const stripe = Math.floor(tx / 8) % 2 === 0;
      tmpCol.copy(stripe ? turfCol : meadowCol);
    } else if (h < 22) {
      tmpCol.copy(meadowCol).lerp(forestCol, Math.min(1, (h - 4) / 14));
      if (steepness > 0.14) {
        tmpCol.lerp(cliffRock, Math.min(1, (steepness - 0.14) * 3.8));
      }
    } else if (h < 38) {
      tmpCol.copy(forestCol).lerp(highRock, (h - 22) / 16);
      if (steepness > 0.16) {
        tmpCol.lerp(cliffRock, Math.min(1, (steepness - 0.16) * 3.5));
      }
    } else {
      // Snow accumulates on flatter peaks, rock shows through on sheer cliffs!
      const snowAmt = Math.max(0, Math.min(1, (h - 36) / 14 - steepness * 2.2));
      tmpCol.copy(highRock).lerp(snowCol, snowAmt);
    }

    colAttr[i * 3] = tmpCol.r;
    colAttr[i * 3 + 1] = tmpCol.g;
    colAttr[i * 3 + 2] = tmpCol.b;
  }
  geo.setAttribute('color', new THREE.BufferAttribute(colAttr, 3));

  const detailTex = createDetailNoiseTexture();
  if (detailTex) disposableTextures.push(detailTex);

  const terrainMesh = new THREE.Mesh(
    geo,
    new THREE.MeshStandardMaterial({
      map: detailTex ?? null,
      vertexColors: true,
      roughness: 0.92,
      metalness: 0.03,
    }),
  );
  terrainMesh.receiveShadow = true;
  root.add(terrainMesh);

  // 3. Animated Shimmering Glacial Lake Water Shader (East Canyon)
  const waterUniforms = {
    uTime: { value: 0 },
    uSunDir: { value: sunVec.clone().normalize() },
  };
  const waterMat = new THREE.ShaderMaterial({
    uniforms: waterUniforms,
    transparent: true,
    vertexShader: `
      varying vec3 vWorldPos;
      void main() {
        vec4 wp = modelMatrix * vec4(position, 1.0);
        vWorldPos = wp.xyz;
        gl_Position = projectionMatrix * viewMatrix * wp;
      }
    `,
    fragmentShader: `
      uniform float uTime;
      uniform vec3 uSunDir;
      varying vec3 vWorldPos;
      void main() {
        vec2 p = vWorldPos.xz * 0.18;
        float w1 = sin(p.x * 1.4 + uTime * 1.1) * cos(p.y * 1.2 - uTime * 0.8);
        float w2 = sin((p.x + p.y) * 2.3 - uTime * 1.6) * 0.5;
        vec3 n = normalize(vec3((w1 + w2) * 0.08, 1.0, (w1 - w2) * 0.08));
        vec3 viewDir = normalize(cameraPosition - vWorldPos);
        float fresnel = pow(1.0 - max(dot(viewDir, n), 0.0), 3.0);
        vec3 halfVec = normalize(uSunDir + viewDir);
        float spec = pow(max(dot(n, halfVec), 0.0), 96.0);
        vec3 deep = vec3(0.05, 0.28, 0.40);
        vec3 shallow = vec3(0.11, 0.52, 0.62);
        vec3 skyRefl = vec3(0.55, 0.76, 0.92);
        vec3 col = mix(deep, shallow, 0.45 + 0.25 * w1);
        col = mix(col, skyRefl, fresnel * 0.55) + vec3(1.0, 0.96, 0.88) * spec * 0.95;
        gl_FragColor = vec4(col, 0.88);
      }
    `,
  });
  const lakePos = enuToThree([112, 18, WATER_LEVEL_M]);
  const lakeMesh = new THREE.Mesh(new THREE.CircleGeometry(72, 64), waterMat);
  lakeMesh.rotation.x = -Math.PI / 2;
  lakeMesh.position.set(lakePos[0], WATER_LEVEL_M, lakePos[2]);
  root.add(lakeMesh);

  // 4. Airfield Asphalt Runway, Helipad, Pit Canopy & Animated Windsock
  const runwayTex = createRunwayTexture();
  if (runwayTex) disposableTextures.push(runwayTex);
  const runway = new THREE.Mesh(
    new THREE.PlaneGeometry(11, 78),
    new THREE.MeshStandardMaterial({
      map: runwayTex ?? null,
      roughness: 0.82,
      metalness: 0.05,
    }),
  );
  runway.rotation.x = -Math.PI / 2;
  const rwPos = enuToThree([-14, -8, 2.66]);
  runway.position.set(rwPos[0], rwPos[1], rwPos[2]);
  runway.receiveShadow = true;
  root.add(runway);

  // Helipad beside runway
  const padPos = enuToThree([0, -24, 2.68]);
  const pad = new THREE.Mesh(
    new THREE.CylinderGeometry(2.4, 2.6, 0.1, 32),
    new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.72 }),
  );
  pad.position.set(padPos[0], padPos[1], padPos[2]);
  pad.receiveShadow = true;
  const padRing = new THREE.Mesh(
    new THREE.RingGeometry(1.75, 2.15, 32),
    new THREE.MeshBasicMaterial({ color: 0xf97316, side: THREE.DoubleSide }),
  );
  padRing.rotation.x = -Math.PI / 2;
  padRing.position.set(padPos[0], padPos[1] + 0.06, padPos[2]);
  root.add(pad, padRing);

  // Animated orange-and-white airfield windsock!
  const sockPivot = new THREE.Group();
  const sockBase = enuToThree([-23, -18, 2.6]);
  const pole = new THREE.Mesh(
    new THREE.CylinderGeometry(0.06, 0.09, 5.2, 10),
    new THREE.MeshStandardMaterial({ color: 0xd1d5db, metalness: 0.7, roughness: 0.3 }),
  );
  pole.position.set(sockBase[0], sockBase[1] + 2.6, sockBase[2]);
  sockPivot.position.set(sockBase[0], sockBase[1] + 5.1, sockBase[2]);
  const sockCone = new THREE.Mesh(
    new THREE.CylinderGeometry(0.14, 0.34, 1.9, 12, 1, true),
    new THREE.MeshStandardMaterial({ color: 0xf97316, side: THREE.DoubleSide, roughness: 0.6 }),
  );
  sockCone.rotation.z = -Math.PI / 2;
  sockCone.position.set(1.05, 0, 0);
  sockPivot.add(sockCone);
  root.add(pole, sockPivot);

  // 5. Render All Static World Landmarks (Hangars, ATC Tower, Radio Masts, Obstacle Yard, Lake Spire)
  const hangarWallMat = new THREE.MeshStandardMaterial({ color: 0xdbe3ec, roughness: 0.65, metalness: 0.15 });
  const hangarRoofMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.55, metalness: 0.35 });
  const glassMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.08, metalness: 0.9 });
  const concreteMat = new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.82, metalness: 0.06 });
  const steelMastMat = new THREE.MeshStandardMaterial({ color: 0xe11d48, roughness: 0.45, metalness: 0.55 });
  const spireRockMat = new THREE.MeshStandardMaterial({ color: 0x575d66, roughness: 0.92 });

  for (const lm of STATIC_WORLD_OBSTACLES) {
    if (lm.kind === 'box') {
      const [cx, cy, cz] = enuToThree(lm.center);
      const sx = lm.halfSize[0] * 2;
      const sy = lm.halfSize[2] * 2;
      const sz = lm.halfSize[1] * 2;

      if (lm.id.includes('hangar')) {
        const body = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), hangarWallMat);
        body.position.set(cx, cy, cz);
        body.castShadow = true;
        body.receiveShadow = true;
        const roof = new THREE.Mesh(new THREE.BoxGeometry(sx + 0.6, 0.55, sz + 0.6), hangarRoofMat);
        roof.position.set(cx, cy + sy * 0.5 + 0.2, cz);
        roof.castShadow = true;
        // Dark open hangar bay door facing the runway (+X)
        const door = new THREE.Mesh(new THREE.PlaneGeometry(sz * 0.72, sy * 0.72), glassMat);
        door.rotation.y = Math.PI / 2;
        door.position.set(cx + sx * 0.5 + 0.05, cy - sy * 0.12, cz);
        root.add(body, roof, door);
      } else if (lm.id === 'lm-tower') {
        const shaft = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.75, sy * 0.78, sz * 0.75), concreteMat);
        shaft.position.set(cx, cy - sy * 0.1, cz);
        shaft.castShadow = true;
        const cab = new THREE.Mesh(new THREE.BoxGeometry(sx * 1.15, sy * 0.24, sz * 1.15), glassMat);
        cab.position.set(cx, cy + sy * 0.36, cz);
        const cap = new THREE.Mesh(new THREE.BoxGeometry(sx * 1.25, 0.45, sz * 1.25), hangarRoofMat);
        cap.position.set(cx, cy + sy * 0.5, cz);
        root.add(shaft, cab, cap);
      } else {
        // Obstacle Yard concrete industrial blocks with hazard stripe
        const blk = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), concreteMat);
        blk.position.set(cx, cy, cz);
        blk.castShadow = true;
        blk.receiveShadow = true;
        const stripe = new THREE.Mesh(
          new THREE.BoxGeometry(sx + 0.12, 0.65, sz + 0.12),
          new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.5 }),
        );
        stripe.position.set(cx, cy + sy * 0.35, cz);
        root.add(blk, stripe);
      }
    } else {
      const h = lm.zMax - lm.zMin;
      const [cx, , cz] = enuToThree([lm.centerXy[0], lm.centerXy[1], 0]);
      if (lm.id.includes('mast')) {
        const mast = new THREE.Mesh(
          new THREE.CylinderGeometry(lm.radius * 0.25, lm.radius * 0.75, h, 8),
          steelMastMat,
        );
        mast.position.set(cx, lm.zMin + h * 0.5, cz);
        mast.castShadow = true;
        const beacon = new THREE.Mesh(
          new THREE.SphereGeometry(0.45, 10, 10),
          new THREE.MeshBasicMaterial({ color: 0xff3b30 }),
        );
        beacon.position.set(cx, lm.zMax + 0.3, cz);
        root.add(mast, beacon);
      } else if (lm.id === 'lm-lake-spire') {
        const spire = new THREE.Mesh(
          new THREE.ConeGeometry(lm.radius * 1.25, h, 7),
          spireRockMat,
        );
        spire.position.set(cx, lm.zMin + h * 0.5, cz);
        spire.castShadow = true;
        spire.receiveShadow = true;
        root.add(spire);
      } else {
        // Obstacle Yard Silos
        const silo = new THREE.Mesh(
          new THREE.CylinderGeometry(lm.radius, lm.radius, h, 18),
          hangarWallMat,
        );
        silo.position.set(cx, lm.zMin + h * 0.5, cz);
        silo.castShadow = true;
        const dome = new THREE.Mesh(
          new THREE.SphereGeometry(lm.radius, 18, 10, 0, Math.PI * 2, 0, Math.PI / 2),
          hangarRoofMat,
        );
        dome.position.set(cx, lm.zMax, cz);
        root.add(silo, dome);
      }
    }
  }

  // 6. Dense Multi-Tier Alpine Pine Forest (avoiding runway, race park, lake & obstacle yard)
  const treeCount = 420;
  const trunkGeo = new THREE.CylinderGeometry(0.2, 0.32, 2.0, 6);
  trunkGeo.translate(0, 1.0, 0);
  const t1Geo = new THREE.ConeGeometry(1.9, 3.4, 7);
  t1Geo.translate(0, 3.0, 0);
  const t2Geo = new THREE.ConeGeometry(1.45, 2.9, 7);
  t2Geo.translate(0, 4.7, 0);
  const t3Geo = new THREE.ConeGeometry(0.95, 2.3, 7);
  t3Geo.translate(0, 6.2, 0);

  const trunkMat = new THREE.MeshStandardMaterial({ color: 0x4b3621, roughness: 0.95 });
  const leafDark = new THREE.MeshStandardMaterial({ color: 0x1a3e28, roughness: 0.88 });
  const leafMid = new THREE.MeshStandardMaterial({ color: 0x224f33, roughness: 0.86 });
  const leafTop = new THREE.MeshStandardMaterial({ color: 0x2b603e, roughness: 0.85 });

  const instTrunk = new THREE.InstancedMesh(trunkGeo, trunkMat, treeCount);
  const instT1 = new THREE.InstancedMesh(t1Geo, leafDark, treeCount);
  const instT2 = new THREE.InstancedMesh(t2Geo, leafMid, treeCount);
  const instT3 = new THREE.InstancedMesh(t3Geo, leafTop, treeCount);

  const dummy = new THREE.Object3D();
  let placed = 0;
  let tSeed = 0x51a7c3;
  const tRand = () => {
    tSeed = (tSeed * 1664525 + 1013904223) >>> 0;
    return tSeed / 4294967296;
  };
  let tries = 0;
  while (placed < treeCount && tries < 4000) {
    tries++;
    const x = (tRand() - 0.5) * 480;
    const y = (tRand() - 0.5) * 460;
    // Keep airfield, race park, and obstacle yard clear
    if (Math.hypot(x + 6, y + 8) < 56) continue;
    if (Math.hypot(x + 78, y - 54) < 34) continue;
    const h = terrainHeightAt('open_world', x, y);
    if (h < WATER_LEVEL_M + 1.8 || h > 29) continue;
    const [tx, ty, tz] = enuToThree([x, y, h]);
    const sc = 0.72 + tRand() * 0.95;
    dummy.position.set(tx, ty - 0.25, tz);
    dummy.scale.set(sc, sc * (0.88 + tRand() * 0.35), sc);
    dummy.rotation.y = tRand() * Math.PI * 2;
    dummy.updateMatrix();
    instTrunk.setMatrixAt(placed, dummy.matrix);
    instT1.setMatrixAt(placed, dummy.matrix);
    instT2.setMatrixAt(placed, dummy.matrix);
    instT3.setMatrixAt(placed, dummy.matrix);
    placed++;
  }
  instTrunk.count = placed;
  instT1.count = placed;
  instT2.count = placed;
  instT3.count = placed;
  instTrunk.instanceMatrix.needsUpdate = true;
  instT1.instanceMatrix.needsUpdate = true;
  instT2.instanceMatrix.needsUpdate = true;
  instT3.instanceMatrix.needsUpdate = true;
  root.add(instTrunk, instT1, instT2, instT3);

  // 7. Numbered Backlit FPV Air-Race Gates / Alpine Rings
  gates.forEach((g, idx) => {
    const [gx, gy, gz] = enuToThree(g.center);
    if (g.widthM <= 6.5) {
      const gateGroup = new THREE.Group();
      gateGroup.position.set(gx, gy, gz);
      gateGroup.rotation.order = 'YXZ';
      gateGroup.rotation.y = g.yawRad - Math.PI / 2;
      gateGroup.rotation.x = g.pitchRad ?? 0;
      gateGroup.rotation.z = g.rollRad ?? 0;

      const w = g.widthM;
      const h = g.heightM;
      const outerThick = 0.28;
      const shellMat = new THREE.MeshStandardMaterial({
        color: 0x1e293b,
        roughness: 0.4,
        metalness: 0.4,
      });
      const ledMat = new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x0284c7,
        emissiveIntensity: 0.95,
        roughness: 0.18,
      });

      const topOuter = new THREE.Mesh(new THREE.BoxGeometry(w + outerThick * 2, outerThick, 0.32), shellMat);
      topOuter.position.set(0, h / 2 + outerThick * 0.5, 0);
      const botOuter = new THREE.Mesh(new THREE.BoxGeometry(w + outerThick * 2, outerThick, 0.32), shellMat);
      botOuter.position.set(0, -h / 2 - outerThick * 0.5, 0);
      const leftOuter = new THREE.Mesh(new THREE.BoxGeometry(outerThick, h, 0.32), shellMat);
      leftOuter.position.set(-w / 2 - outerThick * 0.5, 0, 0);
      const rightOuter = new THREE.Mesh(new THREE.BoxGeometry(outerThick, h, 0.32), shellMat);
      rightOuter.position.set(w / 2 + outerThick * 0.5, 0, 0);
      gateGroup.add(topOuter, botOuter, leftOuter, rightOuter);

      const topLed = new THREE.Mesh(new THREE.BoxGeometry(w, 0.1, 0.35), ledMat);
      topLed.position.set(0, h / 2, 0);
      const botLed = new THREE.Mesh(new THREE.BoxGeometry(w, 0.1, 0.35), ledMat);
      botLed.position.set(0, -h / 2, 0);
      const leftLed = new THREE.Mesh(new THREE.BoxGeometry(0.1, h, 0.35), ledMat);
      leftLed.position.set(-w / 2, 0, 0);
      const rightLed = new THREE.Mesh(new THREE.BoxGeometry(0.1, h, 0.35), ledMat);
      rightLed.position.set(w / 2, 0, 0);
      gateGroup.add(topLed, botLed, leftLed, rightLed);

      // Numbered top banner sign ("GATE 01", "GATE 02", ...)
      const bannerTex = createGateNumberTexture(idx + 1);
      if (bannerTex) {
        disposableTextures.push(bannerTex);
        const banner = new THREE.Mesh(
          new THREE.BoxGeometry(w * 0.72, 0.58, 0.12),
          new THREE.MeshStandardMaterial({ map: bannerTex, roughness: 0.45 }),
        );
        banner.position.set(0, h / 2 + outerThick + 0.32, 0);
        gateGroup.add(banner);
      }

      root.add(gateGroup);
      gateGroup.updateMatrixWorld(true);
      const legMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.65 });
      for (const xLocal of [-w / 2 - outerThick * 0.5, w / 2 + outerThick * 0.5]) {
        const corner = new THREE.Vector3(xLocal, -h / 2 - outerThick, 0).applyMatrix4(gateGroup.matrixWorld);
        const groundY = terrainHeightAt('open_world', corner.x, -corner.z);
        const legHeight = Math.max(0.1, corner.y - groundY);
        const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.12, legHeight, 10), legMat);
        leg.position.set(corner.x, groundY + legHeight / 2, corner.z);
        root.add(leg);
      }
      gateMeshes.set(g.id, topLed);
    } else {
      const ringMat = new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x0284c7,
        emissiveIntensity: 0.85,
        roughness: 0.22,
      });
      const ring = new THREE.Mesh(new THREE.TorusGeometry(g.widthM * 0.5, 0.34, 12, 40), ringMat);
      ring.position.set(gx, gy, gz);
      ring.rotation.order = 'YXZ';
      ring.rotation.y = g.yawRad - Math.PI / 2;
      ring.rotation.x = g.pitchRad ?? 0;
      ring.rotation.z = g.rollRad ?? 0;
      root.add(ring);
      gateMeshes.set(g.id, ring);
    }
  });

  return {
    root,
    gateMeshes,
    setActiveGate(gateId: string | null) {
      for (const [id, mesh] of gateMeshes) {
        const mat = mesh.material as THREE.MeshStandardMaterial;
        if (id === gateId) {
          mat.color.setHex(0xf97316);
          mat.emissive.setHex(0xea580c);
          mat.emissiveIntensity = 1.35;
        } else {
          mat.color.setHex(0x38bdf8);
          mat.emissive.setHex(0x0284c7);
          mat.emissiveIntensity = 0.85;
        }
      }
    },
    update(tSec: number, windSpeed: number, windDirDeg: number) {
      waterUniforms.uTime.value = tSec;
      // Rotate windsock into wind direction + flutter proportional to wind speed
      const rad = (windDirDeg * Math.PI) / 180;
      const flutter = Math.sin(tSec * (4 + windSpeed * 0.9)) * 0.08 * Math.min(1, windSpeed / 4 + 0.25);
      sockPivot.rotation.y = rad + flutter;
      const droop = Math.max(0.05, 0.65 - windSpeed * 0.075);
      sockPivot.rotation.z = -droop;
    },
    dispose() {
      for (const t of disposableTextures) t.dispose();
      root.traverse((obj) => {
        if (obj instanceof THREE.Mesh || obj instanceof THREE.LineSegments) {
          obj.geometry.dispose();
          if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
          else obj.material.dispose();
        }
      });
    },
  };
}
