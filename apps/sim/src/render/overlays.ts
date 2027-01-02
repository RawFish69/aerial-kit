import * as THREE from 'three';
import type { ControllerDebugOverlay } from '../controllers/types';
import { enuToThree, type Vec3 } from '../math/vec3';
import type { PhysicsVectors } from '../physics/types';
import type { Obstacle, Waypoint } from '../planner/types';

/**
 * High-craft 3D visual overlays:
 * - Glowing 3D tube for the planned Minimum-Snap trajectory
 * - Tapered 3D ribbon trail behind the aircraft (no 1-pixel WebGL hairlines!)
 * - Animated 3D click-to-fly Goal Beacon (vertical light column + spinning ring)
 * - Live NMPC horizon ribbon & MPPI candidate trajectory fan
 * - X-Ray physics force vectors & Ghost Replay aircraft
 */
export class SceneOverlays {
  readonly root = new THREE.Group();

  private plannedMesh: THREE.Mesh | null = null;

  // Tapered 3D ribbon trail (2 vertices per sample -> triangle strip)
  private readonly maxTrail = 220;
  private trailPts: THREE.Vector3[] = [];
  private trailGeo: THREE.BufferGeometry;
  private trailMesh: THREE.Mesh;
  private trailPosAttr: THREE.BufferAttribute;
  private trailColAttr: THREE.BufferAttribute;

  private nmpcLine: THREE.Line;
  private mppiGroup = new THREE.Group();
  private debugArrow: THREE.ArrowHelper;

  private xrayGroup = new THREE.Group();
  private xrayArrows: THREE.ArrowHelper[] = [];

  private beaconGroup = new THREE.Group();
  private beaconRing: THREE.Mesh;

  readonly waypointGroup = new THREE.Group();
  readonly obstacleGroup = new THREE.Group();
  readonly ghostGroup = new THREE.Group();
  private ghostVisual: THREE.Object3D | null = null;

  constructor() {
    // Tapered glowing orange ribbon trail
    const maxVerts = this.maxTrail * 2;
    this.trailGeo = new THREE.BufferGeometry();
    this.trailPosAttr = new THREE.BufferAttribute(new Float32Array(maxVerts * 3), 3);
    this.trailColAttr = new THREE.BufferAttribute(new Float32Array(maxVerts * 4), 4);
    this.trailGeo.setAttribute('position', this.trailPosAttr);
    this.trailGeo.setAttribute('color', this.trailColAttr);
    const indices: number[] = [];
    for (let i = 0; i < this.maxTrail - 1; i++) {
      const a = i * 2;
      const b = a + 1;
      const c = a + 2;
      const d = a + 3;
      indices.push(a, b, c, b, d, c);
    }
    this.trailGeo.setIndex(indices);
    this.trailGeo.setDrawRange(0, 0);
    this.trailMesh = new THREE.Mesh(
      this.trailGeo,
      new THREE.MeshBasicMaterial({
        vertexColors: true,
        transparent: true,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    );
    this.trailMesh.frustumCulled = false;

    // NMPC / MPPI horizon line
    const nmpcGeo = new THREE.BufferGeometry();
    nmpcGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(64 * 3), 3));
    nmpcGeo.setDrawRange(0, 0);
    this.nmpcLine = new THREE.Line(
      nmpcGeo,
      new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.95 }),
    );
    this.nmpcLine.frustumCulled = false;

    this.debugArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 1, 0),
      new THREE.Vector3(),
      1,
      0xfacc15,
      0.45,
      0.26,
    );
    this.debugArrow.visible = false;

    for (let i = 0; i < 8; i++) {
      const arrow = new THREE.ArrowHelper(
        new THREE.Vector3(0, 1, 0),
        new THREE.Vector3(),
        1,
        0x22c55e,
        0.26,
        0.16,
      );
      arrow.visible = false;
      this.xrayArrows.push(arrow);
      this.xrayGroup.add(arrow);
    }

    // Animated 3D click-to-fly Goal Beacon
    const beam = new THREE.Mesh(
      new THREE.CylinderGeometry(0.14, 0.42, 28, 16, 1, true),
      new THREE.MeshBasicMaterial({
        color: 0x34d399,
        transparent: true,
        opacity: 0.24,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    );
    beam.position.y = 8;
    const core = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.55, 0),
      new THREE.MeshStandardMaterial({
        color: 0x34d399,
        emissive: 0x10b981,
        emissiveIntensity: 1.2,
        roughness: 0.2,
      }),
    );
    this.beaconRing = new THREE.Mesh(
      new THREE.TorusGeometry(1.15, 0.08, 10, 32),
      new THREE.MeshBasicMaterial({ color: 0x6ee7b7, transparent: true, opacity: 0.9 }),
    );
    this.beaconRing.rotation.x = Math.PI / 2;
    this.beaconGroup.add(beam, core, this.beaconRing);
    this.beaconGroup.visible = false;

    this.rebuildGhost('multirotor');

    this.root.add(
      this.trailMesh,
      this.nmpcLine,
      this.mppiGroup,
      this.debugArrow,
      this.xrayGroup,
      this.beaconGroup,
      this.waypointGroup,
      this.obstacleGroup,
      this.ghostGroup,
    );
  }

  setGoalBeacon(posEnu: Vec3 | null): void {
    if (!posEnu) {
      this.beaconGroup.visible = false;
      return;
    }
    const [tx, ty, tz] = enuToThree(posEnu);
    this.beaconGroup.position.set(tx, ty, tz);
    this.beaconGroup.visible = true;
  }

  animateBeacon(tSec: number): void {
    if (!this.beaconGroup.visible) return;
    this.beaconRing.rotation.z = tSec * 2.4;
    const pulse = 1 + 0.14 * Math.sin(tSec * 4.5);
    this.beaconRing.scale.setScalar(pulse);
  }

  rebuildGhost(kind: 'multirotor' | 'fixed_wing'): void {
    if (this.ghostVisual) {
      this.ghostGroup.remove(this.ghostVisual);
      this.ghostVisual = null;
    }
    const g = new THREE.Group();
    const mat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.36,
      depthWrite: false,
    });
    const wire = new THREE.MeshBasicMaterial({
      color: 0x67e8f9,
      transparent: true,
      opacity: 0.8,
      wireframe: true,
    });
    if (kind === 'multirotor') {
      const body = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.04, 0.20), mat);
      const bodyW = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.04, 0.20), wire);
      g.add(body, bodyW);
      for (const [x, z] of [[-0.09, -0.09], [0.09, -0.09], [-0.09, 0.09], [0.09, 0.09]] as const) {
        const disc = new THREE.Mesh(new THREE.CylinderGeometry(0.065, 0.065, 0.008, 16), mat);
        disc.position.set(x, 0.015, z);
        g.add(disc);
      }
    } else {
      const wing = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.025, 0.16), mat);
      const wingW = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.025, 0.16), wire);
      const nose = new THREE.Mesh(new THREE.ConeGeometry(0.045, 0.14, 8), mat);
      nose.rotation.x = -Math.PI / 2;
      nose.position.set(0, 0, -0.14);
      g.add(wing, wingW, nose);
    }
    this.ghostVisual = g;
    this.ghostGroup.add(g);
    this.ghostGroup.visible = false;
  }

  /** Build a glowing 3D tube along the planned Minimum-Snap trajectory (clearly visible from any distance). */
  setPlannedPolyline(pointsEnu: readonly Vec3[]): void {
    if (this.plannedMesh) {
      this.root.remove(this.plannedMesh);
      this.plannedMesh.geometry.dispose();
      (this.plannedMesh.material as THREE.Material).dispose();
      this.plannedMesh = null;
    }
    if (pointsEnu.length < 2) return;

    // Deduplicate very close points before CatmullRomCurve3
    const pts: THREE.Vector3[] = [];
    for (const p of pointsEnu) {
      const [x, y, z] = enuToThree(p);
      const v = new THREE.Vector3(x, y, z);
      const prev = pts[pts.length - 1];
      if (!prev || prev.distanceToSquared(v) > 0.04) pts.push(v);
    }
    if (pts.length < 2) return;

    const curve = new THREE.CatmullRomCurve3(pts, false);
    const tubeSegs = Math.min(220, Math.max(24, pts.length * 2));
    const geo = new THREE.TubeGeometry(curve, tubeSegs, 0.09, 6, false);
    const mat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.72,
      depthWrite: false,
    });
    const mesh = new THREE.Mesh(geo, mat);
    this.plannedMesh = mesh;
    this.root.add(mesh);
  }

  setMissionMarkers(
    waypoints: readonly Waypoint[],
    obstacles: readonly Obstacle[],
    selectedWaypointId: string | null,
    terrainHeight: (x: number, y: number) => number,
    emphasizeWaypoints: boolean,
  ): void {
    this.clearGroup(this.waypointGroup);
    this.clearGroup(this.obstacleGroup);

    for (let i = 0; i < waypoints.length; i++) {
      const wp = waypoints[i]!;
      const [tx, ty, tz] = enuToThree(wp.position);
      const isSelected = wp.id === selectedWaypointId;

      if (!emphasizeWaypoints && !isSelected) continue; // Keep flight view completely uncluttered!

      const radius = isSelected ? 0.85 : 0.6;
      const sphere = new THREE.Mesh(
        new THREE.SphereGeometry(radius, 16, 12),
        new THREE.MeshStandardMaterial({
          color: isSelected ? 0xfacc15 : i === 0 ? 0x22c55e : 0x38bdf8,
          emissive: isSelected ? 0xca8a04 : i === 0 ? 0x15803d : 0x0284c7,
          emissiveIntensity: 0.75,
          roughness: 0.25,
        }),
      );
      sphere.position.set(tx, ty, tz);
      sphere.userData = { waypointId: wp.id };
      this.waypointGroup.add(sphere);

      const gH = terrainHeight(wp.position[0], wp.position[1]);
      if (ty > gH + 0.3) {
        const stemGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(tx, gH, tz),
          new THREE.Vector3(tx, ty - radius, tz),
        ]);
        const stem = new THREE.Line(
          stemGeo,
          new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.45 }),
        );
        this.waypointGroup.add(stem);
      }
    }

    // User-placed pylons (static landmarks are rendered by terrain.ts)
    for (const obs of obstacles) {
      if (obs.isLandmark || obs.kind !== 'cylinder') continue;
      const h = obs.zMax - obs.zMin;
      const gH = terrainHeight(obs.centerXy[0], obs.centerXy[1]);
      const baseH = Math.max(obs.zMin, gH);
      const [tx, , tz] = enuToThree([obs.centerXy[0], obs.centerXy[1], 0]);

      const pylon = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.28, obs.radius * 0.88, h, 20),
        new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.45, metalness: 0.08 }),
      );
      pylon.position.set(tx, baseH + h * 0.5, tz);
      pylon.castShadow = true;
      pylon.receiveShadow = true;
      pylon.userData = { obstacleId: obs.id };

      const band = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.42, obs.radius * 0.49, 0.85, 20),
        new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.38 }),
      );
      band.position.set(tx, baseH + h * 0.72, tz);

      const collar = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.96, obs.radius * 1.05, 0.32, 20),
        new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.7 }),
      );
      collar.position.set(tx, baseH + 0.16, tz);

      this.obstacleGroup.add(pylon, band, collar);
    }
  }

  pushTrailPoint(posEnu: Vec3): void {
    const [tx, ty, tz] = enuToThree(posEnu);
    const v = new THREE.Vector3(tx, ty, tz);
    const last = this.trailPts[this.trailPts.length - 1];
    if (last && last.distanceToSquared(v) < 0.06) return;

    this.trailPts.push(v);
    if (this.trailPts.length > this.maxTrail) {
      this.trailPts.shift();
    }

    const n = this.trailPts.length;
    if (n < 2) return;

    const posArr = this.trailPosAttr.array as Float32Array;
    const colArr = this.trailColAttr.array as Float32Array;
    const up = new THREE.Vector3(0, 1, 0);
    const tangent = new THREE.Vector3();
    const side = new THREE.Vector3();

    for (let i = 0; i < n; i++) {
      const p = this.trailPts[i]!;
      const frac = i / (n - 1); // 0 = oldest, 1 = aircraft tail
      if (i === 0) tangent.subVectors(this.trailPts[1]!, p);
      else if (i === n - 1) tangent.subVectors(p, this.trailPts[n - 2]!);
      else tangent.subVectors(this.trailPts[i + 1]!, this.trailPts[i - 1]!);

      side.crossVectors(tangent, up);
      if (side.lengthSq() < 1e-5) side.set(1, 0, 0);
      else side.normalize();

      const halfW = 0.02 + frac * 0.12;
      const vi = i * 2;
      posArr[vi * 3 + 0] = p.x + side.x * halfW;
      posArr[vi * 3 + 1] = p.y + side.y * halfW;
      posArr[vi * 3 + 2] = p.z + side.z * halfW;

      posArr[(vi + 1) * 3 + 0] = p.x - side.x * halfW;
      posArr[(vi + 1) * 3 + 1] = p.y - side.y * halfW;
      posArr[(vi + 1) * 3 + 2] = p.z - side.z * halfW;

      const alpha = Math.pow(frac, 1.5) * 0.85;
      // Warm orange -> bright amber near vehicle
      const r = 0.98;
      const g = 0.42 + frac * 0.25;
      const b = 0.08 + frac * 0.08;
      for (const idx of [vi, vi + 1]) {
        colArr[idx * 4 + 0] = r;
        colArr[idx * 4 + 1] = g;
        colArr[idx * 4 + 2] = b;
        colArr[idx * 4 + 3] = alpha;
      }
    }

    this.trailPosAttr.needsUpdate = true;
    this.trailColAttr.needsUpdate = true;
    this.trailGeo.setDrawRange(0, (n - 1) * 6);
  }

  clearTrail(): void {
    this.trailPts = [];
    this.trailGeo.setDrawRange(0, 0);
  }

  updateControllerDebug(debug: ControllerDebugOverlay | undefined, showDebug: boolean): void {
    if (!showDebug || !debug) {
      this.nmpcLine.geometry.setDrawRange(0, 0);
      this.clearGroup(this.mppiGroup);
      this.debugArrow.visible = false;
      return;
    }

    if (debug.plannedPathEnu && debug.plannedPathEnu.length >= 2) {
      const attr = this.nmpcLine.geometry.attributes.position as THREE.BufferAttribute;
      const arr = attr.array as Float32Array;
      const count = Math.min(64, debug.plannedPathEnu.length);
      for (let i = 0; i < count; i++) {
        const [x, y, z] = enuToThree(debug.plannedPathEnu[i]!);
        arr[i * 3] = x;
        arr[i * 3 + 1] = y;
        arr[i * 3 + 2] = z;
      }
      attr.needsUpdate = true;
      this.nmpcLine.geometry.setDrawRange(0, count);
    } else {
      this.nmpcLine.geometry.setDrawRange(0, 0);
    }

    this.clearGroup(this.mppiGroup);
    if (debug.candidatePathsEnu && debug.candidatePathsEnu.length > 0) {
      const fanMat = new THREE.LineBasicMaterial({
        color: 0xc084fc,
        transparent: true,
        opacity: 0.44,
      });
      for (const path of debug.candidatePathsEnu) {
        if (path.length < 2) continue;
        const pts = path.map((p) => {
          const [x, y, z] = enuToThree(p);
          return new THREE.Vector3(x, y, z);
        });
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), fanMat);
        this.mppiGroup.add(line);
      }
    }

    if (debug.vectorOriginEnu && debug.vectorTargetEnu) {
      const o = new THREE.Vector3(...enuToThree(debug.vectorOriginEnu));
      const t = new THREE.Vector3(...enuToThree(debug.vectorTargetEnu));
      const diff = t.clone().sub(o);
      const len = diff.length();
      if (len > 0.08) {
        this.debugArrow.visible = true;
        this.debugArrow.position.copy(o);
        this.debugArrow.setDirection(diff.normalize());
        this.debugArrow.setLength(Math.min(18, len), Math.min(0.6, len * 0.2), Math.min(0.32, len * 0.12));
      } else {
        this.debugArrow.visible = false;
      }
    } else {
      this.debugArrow.visible = false;
    }
  }

  updateXRayVectors(posEnu: Vec3, vectors: PhysicsVectors, enabled: boolean, visualScale: number): void {
    for (const a of this.xrayArrows) a.visible = false;
    if (!enabled) return;

    let idx = 0;
    const setArrow = (originEnu: Vec3, vecEnu: Vec3, scale: number, hexColor: number) => {
      const arrow = this.xrayArrows[idx++];
      if (!arrow) return;
      const [ox, oy, oz] = enuToThree(originEnu);
      const [vx, vy, vz] = enuToThree(vecEnu);
      const v = new THREE.Vector3(vx, vy, vz);
      const len = v.length() * scale;
      if (len < 0.04) return;
      arrow.visible = true;
      arrow.position.set(ox, oy, oz);
      arrow.setDirection(v.normalize());
      arrow.setLength(Math.min(6, len), Math.min(0.3, len * 0.25), Math.min(0.18, len * 0.15));
      arrow.setColor(hexColor);
    };

    if (vectors.rotorThrusts) {
      for (const rt of vectors.rotorThrusts) {
        const relOrigin: Vec3 = [
          posEnu[0] + (rt.originEnu[0] - posEnu[0]) * visualScale,
          posEnu[1] + (rt.originEnu[1] - posEnu[1]) * visualScale,
          posEnu[2] + (rt.originEnu[2] - posEnu[2]) * visualScale,
        ];
        const color = rt.saturation > 0.92 ? 0xef4444 : rt.saturation > 0.65 ? 0xf59e0b : 0x22c55e;
        setArrow(relOrigin, rt.vectorEnu, 0.22, color);
      }
      return;
    }

    if (vectors.liftEnu) setArrow(posEnu, vectors.liftEnu, 0.45, 0x38bdf8);
    if (vectors.dragEnu) setArrow(posEnu, vectors.dragEnu, 0.85, 0xef4444);
    if (vectors.thrustEnu) setArrow(posEnu, vectors.thrustEnu, 0.75, 0xf97316);
    if (vectors.relWindEnu) setArrow(posEnu, vectors.relWindEnu, 0.12, 0xe2e8f0);
  }

  private clearGroup(g: THREE.Group): void {
    while (g.children.length > 0) {
      const child = g.children[0]!;
      g.remove(child);
      if (child instanceof THREE.Mesh || child instanceof THREE.Line) {
        child.geometry.dispose();
        if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose());
        else child.material.dispose();
      }
    }
  }
}
