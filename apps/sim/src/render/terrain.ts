import * as THREE from 'three';
import { enuToThree } from '../math/vec3';
import type { GateSpec } from '../planner/types';

export type SceneId = 'race_arena' | 'alpine_valley';

/**
 * Analytic terrain height in world ENU (metres) shared by physics and 3D mesh.
 */
export function terrainHeightAt(scene: SceneId, xEnu: number, yEnu: number): number {
  if (scene === 'race_arena') {
    // Flat infield with gentle outer berm beyond 34 m
    const r = Math.hypot(xEnu, yEnu);
    if (r <= 34) return 0;
    const t = Math.min(1, (r - 34) / 28);
    return 4.5 * t * t * (0.65 + 0.35 * Math.sin(xEnu * 0.06) * Math.cos(yEnu * 0.06));
  }

  // Alpine valley: low glacial canyon basin around the center, flanked by forested mountain ridges
  const canyon = Math.exp(-(xEnu * xEnu) / (58 * 58) - (yEnu * yEnu) / (46 * 46));
  const ridge1 = 26 * Math.exp(-((yEnu - 78) ** 2) / (44 * 44)) * (0.75 + 0.25 * Math.cos(xEnu * 0.032));
  const ridge2 = 24 * Math.exp(-((yEnu + 80) ** 2) / (46 * 46)) * (0.75 + 0.25 * Math.sin(xEnu * 0.028 + 0.8));
  const eastPeak = 32 * Math.exp(-((xEnu - 128) ** 2 + (yEnu - 18) ** 2) / (56 * 56));
  const westPeak = 28 * Math.exp(-((xEnu + 132) ** 2 + (yEnu + 14) ** 2) / (54 * 54));
  const undulation =
    3.4 * Math.sin(xEnu * 0.042) * Math.cos(yEnu * 0.038) +
    1.5 * Math.sin((xEnu + yEnu) * 0.085);

  const raw = 6.5 + ridge1 + ridge2 + eastPeak + westPeak + undulation - 9.0 * canyon;
  // Lake surface sits at z = 1.2 m
  return Math.max(1.2, raw);
}

export interface BuiltSceneEnvironment {
  readonly root: THREE.Group;
  readonly gateMeshes: Map<string, THREE.Mesh>;
  setActiveGate(gateId: string | null): void;
  dispose(): void;
}

/** Build either the Race Arena or Alpine Valley procedural environment. */
export function buildSceneEnvironment(
  sceneId: SceneId,
  gates: readonly GateSpec[],
  darkMode: boolean,
): BuiltSceneEnvironment {
  const root = new THREE.Group();
  const gateMeshes = new Map<string, THREE.Mesh>();

  // Sky dome gradient
  const skyGeo = new THREE.SphereGeometry(420, 28, 18);
  const skyPos = skyGeo.attributes.position!;
  const skyColors = new Float32Array(skyPos.count * 3);
  const topColor = new THREE.Color(
    sceneId === 'alpine_valley'
      ? darkMode ? 0x10233d : 0x2563a6
      : darkMode ? 0x0d1522 : 0x3b82c4,
  );
  const horizColor = new THREE.Color(
    sceneId === 'alpine_valley'
      ? darkMode ? 0x28435e : 0xaad0ea
      : darkMode ? 0x1c2838 : 0xc6ddf0,
  );
  const c = new THREE.Color();
  for (let i = 0; i < skyPos.count; i++) {
    const y = skyPos.getY(i);
    const t = Math.max(0, Math.min(1, (y + 30) / 340));
    c.copy(horizColor).lerp(topColor, Math.pow(t, 0.65));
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

  if (sceneId === 'race_arena') {
    // Terrain mesh with subtle grass/turf elevation shading
    const size = 160;
    const segs = 96;
    const geo = new THREE.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);
    const posAttr = geo.attributes.position!;
    const colAttr = new Float32Array(posAttr.count * 3);
    const infield = new THREE.Color(darkMode ? 0x1a2621 : 0x456b48);
    const turfAlt = new THREE.Color(darkMode ? 0x1f2e27 : 0x4d7850);
    const berm = new THREE.Color(darkMode ? 0x27352c : 0x5c7c52);
    for (let i = 0; i < posAttr.count; i++) {
      const tx = posAttr.getX(i);
      const tz = posAttr.getZ(i);
      const h = terrainHeightAt('race_arena', tx, -tz);
      posAttr.setY(i, h);
      const stripe = (Math.floor(tx / 6) + Math.floor(tz / 6)) % 2 === 0;
      c.copy(h > 0.25 ? berm : stripe ? infield : turfAlt);
      colAttr[i * 3] = c.r;
      colAttr[i * 3 + 1] = c.g;
      colAttr[i * 3 + 2] = c.b;
    }
    geo.setAttribute('color', new THREE.BufferAttribute(colAttr, 3));
    geo.computeVertexNormals();

    const ground = new THREE.Mesh(
      geo,
      new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.92, metalness: 0.02 }),
    );
    ground.receiveShadow = true;
    root.add(ground);

    // Subtle metric grid over the race infield
    const grid = new THREE.GridHelper(
      68,
      34,
      darkMode ? 0x3b82f6 : 0x1d4ed8,
      darkMode ? 0x293933 : 0x5f8563,
    );
    grid.position.y = 0.03;
    const gMat = grid.material as THREE.Material;
    gMat.transparent = true;
    gMat.opacity = darkMode ? 0.26 : 0.22;
    root.add(grid);

    // Launch pad at origin
    const pad = new THREE.Mesh(
      new THREE.CylinderGeometry(1.4, 1.5, 0.08, 28),
      new THREE.MeshStandardMaterial({ color: 0x2b313c, roughness: 0.75 }),
    );
    pad.position.set(0, 0.04, 0);
    pad.receiveShadow = true;
    const padRing = new THREE.Mesh(
      new THREE.RingGeometry(1.0, 1.25, 28),
      new THREE.MeshBasicMaterial({ color: 0xf97316, side: THREE.DoubleSide }),
    );
    padRing.rotation.x = -Math.PI / 2;
    padRing.position.set(0, 0.09, 0);
    root.add(pad, padRing);
  } else {
    // Alpine valley heightfield mesh
    const size = 380;
    const segs = 128;
    const geo = new THREE.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);
    const posAttr = geo.attributes.position!;
    const colAttr = new Float32Array(posAttr.count * 3);

    const shoreCol = new THREE.Color(darkMode ? 0x2b3338 : 0x6b7268);
    const forestCol = new THREE.Color(darkMode ? 0x1b3326 : 0x2d5839);
    const rockCol = new THREE.Color(darkMode ? 0x3c444d : 0x6e7680);
    const snowCol = new THREE.Color(darkMode ? 0xcad6e2 : 0xeef4f8);

    for (let i = 0; i < posAttr.count; i++) {
      const tx = posAttr.getX(i);
      const tz = posAttr.getZ(i);
      const h = terrainHeightAt('alpine_valley', tx, -tz);
      posAttr.setY(i, h);
      if (h < 2.2) c.copy(shoreCol);
      else if (h < 18) c.copy(forestCol).lerp(rockCol, Math.max(0, (h - 11) / 7));
      else if (h < 28) c.copy(rockCol).lerp(snowCol, (h - 18) / 10);
      else c.copy(snowCol);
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

    // Glacial canyon lake
    const lake = new THREE.Mesh(
      new THREE.CircleGeometry(78, 48),
      new THREE.MeshStandardMaterial({
        color: darkMode ? 0x144560 : 0x22789e,
        roughness: 0.16,
        metalness: 0.45,
        transparent: true,
        opacity: 0.86,
      }),
    );
    lake.rotation.x = -Math.PI / 2;
    lake.position.y = 1.45;
    root.add(lake);

    // Instanced low-poly pine forest on mid-elevation slopes
    const treeCount = 260;
    const coneGeo = new THREE.ConeGeometry(1.6, 5.8, 6);
    coneGeo.translate(0, 3.2, 0);
    const treeMat = new THREE.MeshStandardMaterial({
      color: darkMode ? 0x163525 : 0x1f4d31,
      roughness: 0.88,
    });
    const inst = new THREE.InstancedMesh(coneGeo, treeMat, treeCount);
    const dummy = new THREE.Object3D();
    let placed = 0;
    let seed = 0x51a7c3;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    };
    let tries = 0;
    while (placed < treeCount && tries < 2000) {
      tries++;
      const x = (rand() - 0.5) * 280;
      const y = (rand() - 0.5) * 240;
      const h = terrainHeightAt('alpine_valley', x, y);
      if (h < 3.4 || h > 22) continue;
      const [tx, ty, tz] = enuToThree([x, y, h]);
      const sc = 0.75 + rand() * 0.9;
      dummy.position.set(tx, ty - 0.3, tz);
      dummy.scale.set(sc, sc * (0.9 + rand() * 0.35), sc);
      dummy.rotation.y = rand() * Math.PI * 2;
      dummy.updateMatrix();
      inst.setMatrixAt(placed++, dummy.matrix);
    }
    inst.count = placed;
    inst.instanceMatrix.needsUpdate = true;
    root.add(inst);
  }

  // Build racing gates (Race Arena) or glowing sky rings (Alpine Valley)
  for (const g of gates) {
    const [gx, gy, gz] = enuToThree(g.center);
    if (sceneId === 'race_arena') {
      const gateGroup = new THREE.Group();
      gateGroup.position.set(gx, gy, gz);
      // Gate travel direction in ENU is (cos yaw, sin yaw); in Three.js XZ that is (cos yaw, -sin yaw).
      // Gate plane normal is local +Z, so rotate around Y by yaw - PI/2.
      gateGroup.rotation.y = g.yawRad - Math.PI / 2;

      const w = g.widthM;
      const h = g.heightM;
      const thick = 0.22;
      const frameMat = new THREE.MeshStandardMaterial({
        color: 0x0ea5e9,
        emissive: 0x0369a1,
        emissiveIntensity: 0.45,
        roughness: 0.35,
      });

      const topBar = new THREE.Mesh(new THREE.BoxGeometry(w + thick, thick, thick), frameMat);
      topBar.position.set(0, h / 2, 0);
      const botBar = new THREE.Mesh(new THREE.BoxGeometry(w + thick, thick, thick), frameMat);
      botBar.position.set(0, -h / 2, 0);
      const leftBar = new THREE.Mesh(new THREE.BoxGeometry(thick, h, thick), frameMat);
      leftBar.position.set(-w / 2, 0, 0);
      const rightBar = new THREE.Mesh(new THREE.BoxGeometry(thick, h, thick), frameMat);
      rightBar.position.set(w / 2, 0, 0);
      gateGroup.add(topBar, botBar, leftBar, rightBar);

      // Ground support legs
      const groundY = terrainHeightAt(sceneId, g.center[0], g.center[1]);
      const legHeight = Math.max(0.1, gy - h / 2 - groundY);
      const legMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.7 });
      const legL = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.1, legHeight, 10), legMat);
      legL.position.set(-w / 2, -h / 2 - legHeight / 2, 0);
      const legR = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.1, legHeight, 10), legMat);
      legR.position.set(w / 2, -h / 2 - legHeight / 2, 0);
      gateGroup.add(legL, legR);

      root.add(gateGroup);
      gateMeshes.set(g.id, topBar);
    } else {
      const ringMat = new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x0284c7,
        emissiveIntensity: 0.65,
        roughness: 0.3,
      });
      const ring = new THREE.Mesh(new THREE.TorusGeometry(g.widthM * 0.5, 0.28, 12, 36), ringMat);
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
          mat.emissiveIntensity = 0.9;
        } else {
          mat.color.setHex(0x0ea5e9);
          mat.emissive.setHex(0x0369a1);
          mat.emissiveIntensity = 0.45;
        }
      }
    },
    dispose() {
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
