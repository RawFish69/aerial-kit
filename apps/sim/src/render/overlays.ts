import * as THREE from 'three';
import type { ControllerDebugOverlay } from '../controllers/types';
import { enuToThree, type Vec3 } from '../math/vec3';
import type { PhysicsVectors } from '../physics/types';
import type { Obstacle, Waypoint } from '../planner/types';

/**
 * Manages all dynamic 3D overlays:
 * - Dashed blue planned Minimum-Snap trajectory line
 * - Fading orange flight trail behind the vehicle
 * - Subtle waypoint nodes (expanded cleanly in Plan/Edit mode) & tapered air-race pylons
 * - Live NMPC receding-horizon ribbon & MPPI candidate trajectory fan
 * - X-Ray physics force vectors (rotor thrusts / wing lift, drag, thrust, relative wind)
 * - Ghost replay vehicle silhouette
 */
export class SceneOverlays {
  readonly root = new THREE.Group();

  private plannedLine: THREE.Line | null = null;
  private trailLine: THREE.Line;
  private trailPositions: Float32Array;
  private trailCount = 0;
  private readonly maxTrail = 450;

  private nmpcLine: THREE.Line;
  private mppiGroup = new THREE.Group();
  private debugArrow: THREE.ArrowHelper;

  private xrayGroup = new THREE.Group();
  private xrayArrows: THREE.ArrowHelper[] = [];

  readonly waypointGroup = new THREE.Group();
  readonly obstacleGroup = new THREE.Group();
  readonly ghostGroup = new THREE.Group();
  private ghostVisual: THREE.Object3D | null = null;

  constructor() {
    this.trailPositions = new Float32Array(this.maxTrail * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    trailGeo.setDrawRange(0, 0);
    this.trailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({ color: 0xf97316, transparent: true, opacity: 0.92 }),
    );
    this.trailLine.frustumCulled = false;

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
      0.35,
      0.2,
    );
    this.debugArrow.visible = false;

    for (let i = 0; i < 8; i++) {
      const arrow = new THREE.ArrowHelper(
        new THREE.Vector3(0, 1, 0),
        new THREE.Vector3(),
        1,
        0x22c55e,
        0.24,
        0.14,
      );
      arrow.visible = false;
      this.xrayArrows.push(arrow);
      this.xrayGroup.add(arrow);
    }

    this.rebuildGhost('multirotor');

    this.root.add(
      this.trailLine,
      this.nmpcLine,
      this.mppiGroup,
      this.debugArrow,
      this.xrayGroup,
      this.waypointGroup,
      this.obstacleGroup,
      this.ghostGroup,
    );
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
      opacity: 0.34,
      depthWrite: false,
    });
    const wire = new THREE.MeshBasicMaterial({
      color: 0x67e8f9,
      transparent: true,
      opacity: 0.78,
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

  setPlannedPolyline(pointsEnu: readonly Vec3[]): void {
    if (this.plannedLine) {
      this.root.remove(this.plannedLine);
      this.plannedLine.geometry.dispose();
      (this.plannedLine.material as THREE.Material).dispose();
      this.plannedLine = null;
    }
    if (pointsEnu.length < 2) return;

    const pts = pointsEnu.map((p) => {
      const [x, y, z] = enuToThree(p);
      return new THREE.Vector3(x, y, z);
    });
    const geo = new THREE.BufferGeometry().setFromPoints(pts);
    const mat = new THREE.LineDashedMaterial({
      color: 0x0ea5e9,
      dashSize: 1.0,
      gapSize: 0.45,
      transparent: true,
      opacity: 0.92,
    });
    const line = new THREE.Line(geo, mat);
    line.computeLineDistances();
    this.plannedLine = line;
    this.root.add(line);
  }

  /**
   * Rebuild waypoint markers & tapered air-race slalom pylons.
   * Waypoint markers stay sleek and small during flight (never occluding the drone),
   * and enlarge cleanly when `emphasizeWaypoints` is true (Plan view / edit tool active).
   */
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

      const radius = emphasizeWaypoints ? (isSelected ? 0.65 : 0.48) : isSelected ? 0.24 : 0.14;
      const sphere = new THREE.Mesh(
        new THREE.SphereGeometry(radius, 14, 10),
        new THREE.MeshStandardMaterial({
          color: isSelected ? 0xfacc15 : i === 0 ? 0x22c55e : 0x38bdf8,
          emissive: isSelected ? 0xca8a04 : i === 0 ? 0x15803d : 0x0284c7,
          emissiveIntensity: emphasizeWaypoints ? 0.7 : 0.45,
          transparent: !emphasizeWaypoints,
          opacity: emphasizeWaypoints ? 0.95 : 0.55,
          roughness: 0.3,
        }),
      );
      sphere.position.set(tx, ty, tz);
      sphere.userData = { waypointId: wp.id };
      this.waypointGroup.add(sphere);

      if (emphasizeWaypoints) {
        const gH = terrainHeight(wp.position[0], wp.position[1]);
        if (ty > gH + 0.3) {
          const stemGeo = new THREE.BufferGeometry().setFromPoints([
            new THREE.Vector3(tx, gH, tz),
            new THREE.Vector3(tx, ty - radius, tz),
          ]);
          const stem = new THREE.Line(
            stemGeo,
            new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.4 }),
          );
          this.waypointGroup.add(stem);
        }
      }
    }

    // Tapered air-race inflatable cones (Red Bull / MultiGP style)
    for (const obs of obstacles) {
      const h = obs.zMax - obs.zMin;
      const gH = terrainHeight(obs.centerXy[0], obs.centerXy[1]);
      const baseH = Math.max(obs.zMin, gH);
      const [tx, , tz] = enuToThree([obs.centerXy[0], obs.centerXy[1], 0]);

      const pylon = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.28, obs.radius * 0.88, h, 20),
        new THREE.MeshStandardMaterial({
          color: 0xdc2626,
          roughness: 0.45,
          metalness: 0.08,
        }),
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

      const baseCollar = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.96, obs.radius * 1.05, 0.32, 20),
        new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.7 }),
      );
      baseCollar.position.set(tx, baseH + 0.16, tz);

      this.obstacleGroup.add(pylon, band, baseCollar);
    }
  }

  pushTrailPoint(posEnu: Vec3): void {
    const [tx, ty, tz] = enuToThree(posEnu);
    if (this.trailCount > 0) {
      const lx = this.trailPositions[(this.trailCount - 1) * 3]!;
      const ly = this.trailPositions[(this.trailCount - 1) * 3 + 1]!;
      const lz = this.trailPositions[(this.trailCount - 1) * 3 + 2]!;
      if (Math.hypot(tx - lx, ty - ly, tz - lz) < 0.14) return;
    }

    if (this.trailCount >= this.maxTrail) {
      this.trailPositions.copyWithin(0, 3);
      this.trailCount = this.maxTrail - 1;
    }
    this.trailPositions[this.trailCount * 3] = tx;
    this.trailPositions[this.trailCount * 3 + 1] = ty;
    this.trailPositions[this.trailCount * 3 + 2] = tz;
    this.trailCount++;

    const attr = this.trailLine.geometry.attributes.position as THREE.BufferAttribute;
    attr.needsUpdate = true;
    this.trailLine.geometry.setDrawRange(0, this.trailCount);
  }

  clearTrail(): void {
    this.trailCount = 0;
    this.trailLine.geometry.setDrawRange(0, 0);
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
        opacity: 0.38,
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
