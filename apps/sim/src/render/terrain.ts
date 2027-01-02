import * as THREE from 'three';
import { enuToThree } from '../math/vec3';
import type { GateSpec } from '../planner/types';

export type SceneId = 'race_arena' | 'alpine_valley';

/**
 * Analytic terrain height in world ENU (metres) shared by physics and 3D mesh.
 */
export function terrainHeightAt(scene: SceneId, xEnu: number, yEnu: number): number {
  if (scene === 'race_arena') {
    const r = Math.hypot(xEnu, yEnu);
    if (r <= 36) return 0;
    const t = Math.min(1, (r - 36) / 30);
    return (
      5.2 *
      t *
      t *
      (0.65 + 0.25 * Math.sin(xEnu * 0.055) * Math.cos(yEnu * 0.055) + 0.1 * Math.cos(xEnu * 0.12))
    );
  }

  // Alpine valley: glacial canyon basin flanked by jagged mountain ridges
  const canyon = Math.exp(-(xEnu * xEnu) / (58 * 58) - (yEnu * yEnu) / (46 * 46));
  const ridge1 =
    32 * Math.exp(-((yEnu - 82) ** 2) / (42 * 42)) * (0.72 + 0.28 * Math.cos(xEnu * 0.034));
  const ridge2 =
    29 * Math.exp(-((yEnu + 84) ** 2) / (44 * 44)) * (0.72 + 0.28 * Math.sin(xEnu * 0.029 + 0.8));
  const eastPeak = 40 * Math.exp(-((xEnu - 132) ** 2 + (yEnu - 18) ** 2) / (54 * 54));
  const westPeak = 35 * Math.exp(-((xEnu + 134) ** 2 + (yEnu + 14) ** 2) / (52 * 52));
  const crags =
    3.6 * Math.sin(xEnu * 0.045) * Math.cos(yEnu * 0.041) +
    1.8 * Math.sin((xEnu * 0.09 + yEnu * 0.07)) +
    0.85 * Math.cos(xEnu * 0.17 - yEnu * 0.14);

  const raw = 7.0 + ridge1 + ridge2 + eastPeak + westPeak + crags - 9.5 * canyon;
  return Math.max(1.2, raw);
}

export interface BuiltSceneEnvironment {
  readonly root: THREE.Group;
  readonly gateMeshes: Map<string, THREE.Mesh>;
  setActiveGate(gateId: string | null): void;
  dispose(): void;
}

/** Generate a crisp procedural mowed-turf texture in memory (zero network downloads). */
function createTurfTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  ctx.fillStyle = '#3b6642';
  ctx.fillRect(0, 0, 256, 256);

  // Subtle mowed lawn stripes
  ctx.fillStyle = '#42704a';
  for (let x = 0; x < 256; x += 64) {
    ctx.fillRect(x, 0, 32, 256);
  }

  // Fine organic turf speckle
  let seed = 0x918273;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < 4000; i++) {
    const x = rand() * 256;
    const y = rand() * 256;
    const bright = rand() > 0.5;
    ctx.fillStyle = bright ? 'rgba(130, 175, 115, 0.14)' : 'rgba(20, 42, 24, 0.14)';
    ctx.fillRect(x, y, 2, 2);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(22, 22);
  return tex;
}

/** Add soft low-poly cloud puffs high in the sky for depth & motion cues in FPV/Chase. */
function addSkyClouds(root: THREE.Group, count: number, altMin: number, spread: number): void {
  const cloudMat = new THREE.MeshStandardMaterial({
    color: 0xf8fafc,
    roughness: 0.95,
    metalness: 0.0,
    transparent: true,
    opacity: 0.78,
  });
  let seed = 0x44aa21;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  const puffGeo = new THREE.DodecahedronGeometry(1, 1);

  for (let i = 0; i < count; i++) {
    const g = new THREE.Group();
    const angle = (i / count) * Math.PI * 2 + rand() * 0.4;
    const dist = spread * (0.45 + rand() * 0.55);
    g.position.set(
      Math.cos(angle) * dist,
      altMin + rand() * 26,
      Math.sin(angle) * dist,
    );
    const puffs = 3 + Math.floor(rand() * 3);
    for (let p = 0; p < puffs; p++) {
      const m = new THREE.Mesh(puffGeo, cloudMat);
      const sx = 8 + rand() * 10;
      const sy = 3.2 + rand() * 3.5;
      const sz = 6 + rand() * 8;
      m.scale.set(sx, sy, sz);
      m.position.set((p - puffs * 0.5) * 6.5, (rand() - 0.5) * 2.0, (rand() - 0.5) * 4.5);
      g.add(m);
    }
    root.add(g);
  }
}

/** Build either the Race Arena or Alpine Valley procedural environment. */
export function buildSceneEnvironment(
  sceneId: SceneId,
  gates: readonly GateSpec[],
  darkMode: boolean,
): BuiltSceneEnvironment {
  const root = new THREE.Group();
  const gateMeshes = new Map<string, THREE.Mesh>();
  const disposableTextures: THREE.Texture[] = [];

  // Crisp sunlit outdoor sky (even with dark UI chrome, an outdoor flight sim should feel bright & readable)
  const skyGeo = new THREE.SphereGeometry(440, 32, 20);
  const skyPos = skyGeo.attributes.position!;
  const skyColors = new Float32Array(skyPos.count * 3);
  const zenith = new THREE.Color(
    sceneId === 'alpine_valley'
      ? darkMode ? 0x1e4e8c : 0x2563b8
      : darkMode ? 0x1f497d : 0x2d6fc2,
  );
  const horizon = new THREE.Color(
    sceneId === 'alpine_valley'
      ? darkMode ? 0x8eb8d9 : 0xc5dff2
      : darkMode ? 0x87adc9 : 0xcce0f0,
  );
  const c = new THREE.Color();
  for (let i = 0; i < skyPos.count; i++) {
    const y = skyPos.getY(i);
    const t = Math.max(0, Math.min(1, (y + 20) / 300));
    c.copy(horizon).lerp(zenith, Math.pow(t, 0.58));
    skyColors[i * 3] = c.r;
    skyColors[i * 3 + 1] = c.g;
    skyColors[i * 3 + 2] = c.b;
  }
  skyGeo.setAttribute('color', new THREE.BufferAttribute(skyColors, 3));
  const sky = new THREE.Mesh(
    skyGeo,
    new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide, depthWrite: false }),
  );
  root.add(sky);

  addSkyClouds(root, 14, sceneId === 'alpine_valley' ? 85 : 42, sceneId === 'alpine_valley' ? 240 : 120);

  if (sceneId === 'race_arena') {
    const size = 180;
    const segs = 96;
    const geo = new THREE.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);
    const posAttr = geo.attributes.position!;
    const colAttr = new Float32Array(posAttr.count * 3);
    const infield = new THREE.Color(0xcce0cc);
    const bermCol = new THREE.Color(0x95ad88);
    for (let i = 0; i < posAttr.count; i++) {
      const tx = posAttr.getX(i);
      const tz = posAttr.getZ(i);
      const h = terrainHeightAt('race_arena', tx, -tz);
      posAttr.setY(i, h);
      c.copy(h > 0.35 ? bermCol : infield);
      colAttr[i * 3] = c.r;
      colAttr[i * 3 + 1] = c.g;
      colAttr[i * 3 + 2] = c.b;
    }
    geo.setAttribute('color', new THREE.BufferAttribute(colAttr, 3));
    geo.computeVertexNormals();

    const turfTex = createTurfTexture();
    if (turfTex) disposableTextures.push(turfTex);

    const ground = new THREE.Mesh(
      geo,
      new THREE.MeshStandardMaterial({
        map: turfTex ?? null,
        vertexColors: true,
        roughness: 0.92,
        metalness: 0.02,
      }),
    );
    ground.receiveShadow = true;
    root.add(ground);

    // Subtle airfield perimeter boundary ring + metric grid
    const grid = new THREE.GridHelper(72, 36, 0x38bdf8, 0xffffff);
    grid.position.y = 0.025;
    const gMat = grid.material as THREE.Material;
    gMat.transparent = true;
    gMat.opacity = 0.14;
    root.add(grid);

    // Concrete launch pad with crisp orange H-ring
    const pad = new THREE.Mesh(
      new THREE.CylinderGeometry(1.5, 1.65, 0.08, 32),
      new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.72 }),
    );
    pad.position.set(0, 0.04, 0);
    pad.receiveShadow = true;
    const padRing = new THREE.Mesh(
      new THREE.RingGeometry(1.05, 1.32, 32),
      new THREE.MeshBasicMaterial({ color: 0xf97316, side: THREE.DoubleSide }),
    );
    padRing.rotation.x = -Math.PI / 2;
    padRing.position.set(0, 0.085, 0);
    root.add(pad, padRing);
  } else {
    // Alpine valley heightfield mesh with richer biome coloring
    const size = 400;
    const segs = 144;
    const geo = new THREE.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);
    const posAttr = geo.attributes.position!;
    const colAttr = new Float32Array(posAttr.count * 3);

    const shoreCol = new THREE.Color(0x6c726b);
    const meadowCol = new THREE.Color(0x3b6941);
    const forestCol = new THREE.Color(0x284e34);
    const rockCol = new THREE.Color(0x6b727d);
    const snowCol = new THREE.Color(0xeef4fa);

    for (let i = 0; i < posAttr.count; i++) {
      const tx = posAttr.getX(i);
      const tz = posAttr.getZ(i);
      const h = terrainHeightAt('alpine_valley', tx, -tz);
      posAttr.setY(i, h);
      const noise = 0.5 + 0.5 * Math.sin(tx * 0.11) * Math.cos(tz * 0.13);
      if (h < 2.2) {
        c.copy(shoreCol);
      } else if (h < 10) {
        c.copy(meadowCol).lerp(forestCol, (h - 2.2) / 7.8);
      } else if (h < 22) {
        c.copy(forestCol).lerp(rockCol, Math.min(1, (h - 10) / 11 + noise * 0.15));
      } else if (h < 31) {
        c.copy(rockCol).lerp(snowCol, (h - 22) / 9);
      } else {
        c.copy(snowCol);
      }
      colAttr[i * 3] = c.r;
      colAttr[i * 3 + 1] = c.g;
      colAttr[i * 3 + 2] = c.b;
    }
    geo.setAttribute('color', new THREE.BufferAttribute(colAttr, 3));
    geo.computeVertexNormals();

    const terrain = new THREE.Mesh(
      geo,
      new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9, metalness: 0.04 }),
    );
    terrain.receiveShadow = true;
    root.add(terrain);

    // Glacial turquoise canyon lake
    const lake = new THREE.Mesh(
      new THREE.CircleGeometry(78, 56),
      new THREE.MeshStandardMaterial({
        color: 0x1d7a9e,
        roughness: 0.14,
        metalness: 0.42,
        transparent: true,
        opacity: 0.88,
      }),
    );
    lake.rotation.x = -Math.PI / 2;
    lake.position.y = 1.48;
    root.add(lake);

    // Multi-tier instanced alpine pine trees (trunks + 3 foliage tiers)
    const treeCount = 240;
    const trunkGeo = new THREE.CylinderGeometry(0.18, 0.28, 1.6, 6);
    trunkGeo.translate(0, 0.8, 0);
    const tier1Geo = new THREE.ConeGeometry(1.7, 3.0, 7);
    tier1Geo.translate(0, 2.6, 0);
    const tier2Geo = new THREE.ConeGeometry(1.3, 2.6, 7);
    tier2Geo.translate(0, 4.1, 0);
    const tier3Geo = new THREE.ConeGeometry(0.85, 2.1, 7);
    tier3Geo.translate(0, 5.4, 0);

    const trunkMat = new THREE.MeshStandardMaterial({ color: 0x4b3621, roughness: 0.95 });
    const leafDark = new THREE.MeshStandardMaterial({ color: 0x1b432b, roughness: 0.88 });
    const leafMid = new THREE.MeshStandardMaterial({ color: 0x245537, roughness: 0.86 });
    const leafTop = new THREE.MeshStandardMaterial({ color: 0x2e6642, roughness: 0.85 });

    const instTrunk = new THREE.InstancedMesh(trunkGeo, trunkMat, treeCount);
    const instT1 = new THREE.InstancedMesh(tier1Geo, leafDark, treeCount);
    const instT2 = new THREE.InstancedMesh(tier2Geo, leafMid, treeCount);
    const instT3 = new THREE.InstancedMesh(tier3Geo, leafTop, treeCount);

    const dummy = new THREE.Object3D();
    let placed = 0;
    let seed = 0x51a7c3;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    };
    let tries = 0;
    while (placed < treeCount && tries < 2400) {
      tries++;
      const x = (rand() - 0.5) * 290;
      const y = (rand() - 0.5) * 250;
      const h = terrainHeightAt('alpine_valley', x, y);
      if (h < 3.2 || h > 21) continue;
      const [tx, ty, tz] = enuToThree([x, y, h]);
      const sc = 0.72 + rand() * 0.85;
      dummy.position.set(tx, ty - 0.2, tz);
      dummy.scale.set(sc, sc * (0.9 + rand() * 0.3), sc);
      dummy.rotation.y = rand() * Math.PI * 2;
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
  }

  // Build sleek FPV Air-Race Gates (Race Arena) or glowing sky rings (Alpine Valley)
  for (const g of gates) {
    const [gx, gy, gz] = enuToThree(g.center);
    if (sceneId === 'race_arena') {
      const gateGroup = new THREE.Group();
      gateGroup.position.set(gx, gy, gz);
      gateGroup.rotation.y = g.yawRad - Math.PI / 2;

      const w = g.widthM;
      const h = g.heightM;
      const outerThick = 0.26;
      const shellMat = new THREE.MeshStandardMaterial({
        color: 0x1e293b,
        roughness: 0.45,
        metalness: 0.35,
      });
      const ledMat = new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x0284c7,
        emissiveIntensity: 0.85,
        roughness: 0.2,
      });

      // Dark outer carbon-style frame
      const topOuter = new THREE.Mesh(new THREE.BoxGeometry(w + outerThick * 2, outerThick, 0.28), shellMat);
      topOuter.position.set(0, h / 2 + outerThick * 0.5, 0);
      const botOuter = new THREE.Mesh(new THREE.BoxGeometry(w + outerThick * 2, outerThick, 0.28), shellMat);
      botOuter.position.set(0, -h / 2 - outerThick * 0.5, 0);
      const leftOuter = new THREE.Mesh(new THREE.BoxGeometry(outerThick, h, 0.28), shellMat);
      leftOuter.position.set(-w / 2 - outerThick * 0.5, 0, 0);
      const rightOuter = new THREE.Mesh(new THREE.BoxGeometry(outerThick, h, 0.28), shellMat);
      rightOuter.position.set(w / 2 + outerThick * 0.5, 0, 0);
      gateGroup.add(topOuter, botOuter, leftOuter, rightOuter);

      // Glowing LED inner rim
      const topLed = new THREE.Mesh(new THREE.BoxGeometry(w, 0.09, 0.31), ledMat);
      topLed.position.set(0, h / 2, 0);
      const botLed = new THREE.Mesh(new THREE.BoxGeometry(w, 0.09, 0.31), ledMat);
      botLed.position.set(0, -h / 2, 0);
      const leftLed = new THREE.Mesh(new THREE.BoxGeometry(0.09, h, 0.31), ledMat);
      leftLed.position.set(-w / 2, 0, 0);
      const rightLed = new THREE.Mesh(new THREE.BoxGeometry(0.09, h, 0.31), ledMat);
      rightLed.position.set(w / 2, 0, 0);
      gateGroup.add(topLed, botLed, leftLed, rightLed);

      // Support legs to ground
      const groundY = terrainHeightAt(sceneId, g.center[0], g.center[1]);
      const legHeight = Math.max(0.1, gy - h / 2 - outerThick - groundY);
      const legMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.65 });
      const legL = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.11, legHeight, 10), legMat);
      legL.position.set(-w / 2 - outerThick * 0.5, -h / 2 - outerThick - legHeight / 2, 0);
      const legR = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.11, legHeight, 10), legMat);
      legR.position.set(w / 2 + outerThick * 0.5, -h / 2 - outerThick - legHeight / 2, 0);
      gateGroup.add(legL, legR);

      root.add(gateGroup);
      gateMeshes.set(g.id, topLed);
    } else {
      const ringMat = new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x0284c7,
        emissiveIntensity: 0.75,
        roughness: 0.25,
      });
      const ring = new THREE.Mesh(new THREE.TorusGeometry(g.widthM * 0.5, 0.32, 12, 40), ringMat);
      ring.position.set(gx, gy, gz);
      ring.rotation.y = g.yawRad - Math.PI / 2;
      root.add(ring);
      gateMeshes.set(g.id, ring);
    }
  }

  return {
    root,
    gateMeshes,
    setActiveGate(gateId: string | null) {
      for (const [id, mesh] of gateMeshes) {
        const mat = mesh.material as THREE.MeshStandardMaterial;
        if (id === gateId) {
          mat.color.setHex(0xf97316);
          mat.emissive.setHex(0xea580c);
          mat.emissiveIntensity = 1.2;
        } else {
          mat.color.setHex(0x38bdf8);
          mat.emissive.setHex(0x0284c7);
          mat.emissiveIntensity = 0.75;
        }
      }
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
