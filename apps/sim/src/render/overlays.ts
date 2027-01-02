import * as THREE from 'three';
import type { ControllerDebugOverlay } from '../controllers/types';
import { enuToThree, type Vec3 } from '../math/vec3';
import type { PhysicsVectors } from '../physics/types';
import type { Obstacle, Waypoint } from '../planner/types';

/**
 * Manages all dynamic 3D overlays:
 * - Dashed blue planned Minimum-Snap trajectory line
 * - Fading orange flight trail behind the vehicle
 * - Interactive waypoint spheres & obstacle pylons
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
  private readonly maxTrail = 420;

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
    // Orange flight trail
    this.trailPositions = new Float32Array(this.maxTrail * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    trailGeo.setDrawRange(0, 0);
    this.trailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({ color: 0xf97316, transparent: true, opacity: 0.9 }),
    );
    this.trailLine.frustumCulled = false;

    // NMPC / MPPI nominal receding horizon curve (mint-cyan)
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

    // Pre-allocate up to 8 X-Ray physics arrows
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

    // Build translucent cyan ghost silhouette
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
      wireframe: false,
      depthWrite: false,
    });
    const wire = new THREE.MeshBasicMaterial({
      color: 0x67e8f9,
      transparent: true,
      opacity: 0.75,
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

  /** Update the dashed blue planned minimum-snap line. */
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
      color: 0x38bdf8,
      dashSize: 0.9,
      gapSize: 0.45,
      transparent: true,
      opacity: 0.92,
    });
    const line = new THREE.Line(geo, mat);
    line.computeLineDistances();
    this.plannedLine = line;
    this.root.add(line);
  }

  /** Rebuild interactive waypoint markers & obstacle pylons. */
  setMissionMarkers(
    waypoints: readonly Waypoint[],
    obstacles: readonly Obstacle[],
    selectedWaypointId: string | null,
    terrainHeight: (x: number, y: number) => number,
  ): void {
    this.clearGroup(this.waypointGroup);
    this.clearGroup(this.obstacleGroup);

    for (let i = 0; i < waypoints.length; i++) {
      const wp = waypoints[i]!;
      const [tx, ty, tz] = enuToThree(wp.position);
      const isSelected = wp.id === selectedWaypointId;

      const sphere = new THREE.Mesh(
        new THREE.SphereGeometry(isSelected ? 0.55 : 0.42, 16, 12),
        new THREE.MeshStandardMaterial({
          color: isSelected ? 0xfacc15 : i === 0 ? 0x22c55e : 0x38bdf8,
          emissive: isSelected ? 0xca8a04 : i === 0 ? 0x15803d : 0x0284c7,
          emissiveIntensity: 0.55,
          roughness: 0.3,
        }),
      );
      sphere.position.set(tx, ty, tz);
      sphere.userData = { waypointId: wp.id };
      this.waypointGroup.add(sphere);

      // Vertical stem to ground so 3D altitude is easy to read
      const gH = terrainHeight(wp.position[0], wp.position[1]);
      if (ty > gH + 0.3) {
        const stemGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(tx, gH, tz),
          new THREE.Vector3(tx, ty - 0.3, tz),
        ]);
        const stem = new THREE.Line(
          stemGeo,
          new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.3 }),
        );
        this.waypointGroup.add(stem);
      }
    }

    for (const obs of obstacles) {
      const h = obs.zMax - obs.zMin;
      const gH = terrainHeight(obs.centerXy[0], obs.centerXy[1]);
      const baseH = Math.max(obs.zMin, gH);
      const [tx, , tz] = enuToThree([obs.centerXy[0], obs.centerXy[1], 0]);

      const pylon = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.85, obs.radius, h, 20),
        new THREE.MeshStandardMaterial({
          color: 0xef4444,
          emissive: 0x7f1d1d,
          emissiveIntensity: 0.28,
          roughness: 0.45,
        }),
      );
      pylon.position.set(tx, baseH + h * 0.5, tz);
      pylon.castShadow = true;
      pylon.receiveShadow = true;
      pylon.userData = { obstacleId: obs.id };

      // White visibility band near top
      const band = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius * 0.89, obs.radius * 0.91, 0.7, 20),
        new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.4 }),
      );
      band.position.set(tx, baseH + h * 0.75, tz);
      this.obstacleGroup.add(pylon, band);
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

    // Receding-horizon ribbon (NMPC / MPPI nominal)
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

    // MPPI candidate trajectory ghost fan
    this.clearGroup(this.mppiGroup);
    if (debug.candidatePathsEnu && debug.candidatePathsEnu.length > 0) {
      const fanMat = new THREE.LineBasicMaterial({
        color: 0xc084fc,
        transparent: true,
        opacity: 0.32,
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

    // L1 lookahead / desired thrust vector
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

  /** X-Ray mode: render per-rotor thrust arrows or wing aero (Lift / Drag / Thrust / Wind) vectors. */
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
        // Scale offset from CG by visualScale so arrows sit right on the rendered props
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

    // Fixed-wing aero vectors (Lift = cyan, Drag = red, Thrust = orange, Rel Wind = white)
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
