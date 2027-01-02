import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import type { AirframeSpec, FixedWingSpec, MultirotorSpec } from '../airframes/specs';
import type { ControllerDebugOverlay } from '../controllers/types';
import {
  bodyQuatToThreeMat3,
  enuToThree,
  threeToEnu,
  type Quat,
  type Vec3,
} from '../math/vec3';
import type { PhysicsVectors, SimState } from '../physics/types';
import type { GateSpec, Obstacle, Waypoint } from '../planner/types';
import { loadCadWingVisual, toThreeCoords, type VehicleVisual } from './cadWings';
import { SceneOverlays } from './overlays';
import { buildProceduralQuadVisual } from './proceduralQuad';
import {
  buildSceneEnvironment,
  terrainHeightAt,
  WORLD_HALF_EXTENT,
  type BuiltSceneEnvironment,
  type SceneId,
} from './terrain';

export type CameraMode = 'follow' | 'fpv' | 'free' | 'map';
export type EditTool = 'none' | 'fly_to' | 'add_waypoint' | 'add_obstacle' | 'drag_waypoint';

export interface ViewportCallbacks {
  /** Fired on right-click anywhere (or left-click in fly_to mode) with exact terrain-cleared ENU coordinate. */
  onFlyToPoint?: (posEnu: Vec3) => void;
  onAddWaypoint?: (posEnu: Vec3) => void;
  onAddObstacle?: (centerXy: [number, number]) => void;
  onMoveWaypoint?: (id: string, posEnu: Vec3) => void;
  onSelectWaypoint?: (id: string | null) => void;
}

const NO_WEBGL = typeof navigator !== 'undefined' && /jsdom/i.test(navigator.userAgent);

/**
 * Full-viewport Three.js WebGL engine for the 600 m open-world simulator.
 *
 * Zero-fight mouse interaction:
 * - Left-drag ALWAYS orbits cleanly (never fights you or yanks back!)
 * - Scroll wheel ALWAYS zooms smoothly (1.2 m close-up to 340 m full-valley map)
 * - Right-click (< 6 px move) ANYWHERE on the map drops a 3D Goal Beacon and routes A* + MinSnap there!
 * - Right-drag (>= 6 px) pans in Free/Map view
 * - Double-click re-centers cleanly behind the aircraft
 */
export class SimViewport {
  private readonly container: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer | null = null;
  private readonly scene = new THREE.Scene();
  private readonly camera: THREE.PerspectiveCamera;
  private readonly orbit: OrbitControls | null = null;
  private readonly overlays = new SceneOverlays();
  private readonly callbacks: ViewportCallbacks;

  private env: BuiltSceneEnvironment | null = null;
  private vehicleVisual: VehicleVisual | null = null;
  private vehicleAbort: AbortController | null = null;
  private activeSpec: AirframeSpec | null = null;
  private cameraMode: CameraMode = 'follow';
  private editTool: EditTool = 'none';
  private darkMode = true;

  private needsCameraSnap = true;
  private lastVehPos = new THREE.Vector3();

  private raycaster = new THREE.Raycaster();
  private pointerNdc = new THREE.Vector2();
  private pointerDownClient: [number, number] | null = null;
  private pointerDownButton = 0;
  private draggingWpId: string | null = null;
  private dragPlaneY = 6.0;

  private resizeObserver: ResizeObserver | null = null;
  private envTex: THREE.Texture | null = null;

  constructor(container: HTMLElement, callbacks: ViewportCallbacks = {}) {
    this.container = container;
    this.callbacks = callbacks;

    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    this.camera = new THREE.PerspectiveCamera(58, w / h, 0.1, 1600);
    this.camera.position.set(0, 12, 16);

    this.scene.add(this.overlays.root);
    this.setupLighting();

    if (!NO_WEBGL) {
      const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(w, h);
      renderer.shadowMap.enabled = true;
      renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.02;
      container.appendChild(renderer.domElement);
      this.renderer = renderer;

      const pmrem = new THREE.PMREMGenerator(renderer);
      this.envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
      this.scene.environment = this.envTex;
      pmrem.dispose();

      const orbit = new OrbitControls(this.camera, renderer.domElement);
      orbit.enableDamping = true;
      orbit.dampingFactor = 0.075;
      orbit.minDistance = 1.2;
      orbit.maxDistance = 360;
      orbit.maxPolarAngle = Math.PI * 0.49;
      orbit.enabled = true;
      this.orbit = orbit;

      renderer.domElement.style.cursor = 'grab';
      renderer.domElement.addEventListener('pointerdown', this.onPointerDown);
      renderer.domElement.addEventListener('pointermove', this.onPointerMove);
      renderer.domElement.addEventListener('pointerup', this.onPointerUp);
      renderer.domElement.addEventListener('dblclick', this.onDoubleClick);
      renderer.domElement.addEventListener('contextmenu', this.onContextMenu);

      this.resizeObserver = new ResizeObserver(() => this.resize());
      this.resizeObserver.observe(container);
    }
  }

  private setupLighting(): void {
    const hemi = new THREE.HemisphereLight(0xe0f2fe, 0x3b4d3e, 0.95);
    hemi.position.set(0, 120, 0);
    this.scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xfffbeb, 1.95);
    sun.position.set(95, 130, 75);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    sun.shadow.camera.near = 10;
    sun.shadow.camera.far = 420;
    const d = 140;
    sun.shadow.camera.left = -d;
    sun.shadow.camera.right = d;
    sun.shadow.camera.top = d;
    sun.shadow.camera.bottom = -d;
    sun.shadow.bias = -0.0005;
    this.scene.add(sun);

    const rim = new THREE.DirectionalLight(0x93c5fd, 0.45);
    rim.position.set(-80, 45, -70);
    this.scene.add(rim);
  }

  setDarkMode(dark: boolean): void {
    this.darkMode = dark;
    // Soft atmospheric depth haze across the 600 m valley
    this.scene.fog = new THREE.FogExp2(dark ? 0x99bdd9 : 0xcce2f4, 0.00115);
  }

  setSceneEnvironment(sceneId: SceneId, gates: readonly GateSpec[]): void {
    if (this.env) {
      this.scene.remove(this.env.root);
      this.env.dispose();
    }
    this.env = buildSceneEnvironment(sceneId, gates, this.darkMode);
    this.scene.add(this.env.root);
    this.setDarkMode(this.darkMode);
  }

  setActiveGate(gateId: string | null): void {
    this.env?.setActiveGate(gateId);
  }

  setGoalBeacon(posEnu: Vec3 | null): void {
    this.overlays.setGoalBeacon(posEnu);
  }

  async setVehicle(spec: AirframeSpec, baseUrl: string): Promise<void> {
    this.activeSpec = spec;
    this.needsCameraSnap = true;
    this.vehicleAbort?.abort();
    const abort = new AbortController();
    this.vehicleAbort = abort;

    if (this.vehicleVisual) {
      this.scene.remove(this.vehicleVisual.group);
      this.vehicleVisual.dispose();
      this.vehicleVisual = null;
    }

    this.overlays.rebuildGhost(spec.kind);

    let visual: VehicleVisual;
    if (spec.kind === 'multirotor') {
      visual = buildProceduralQuadVisual(spec as MultirotorSpec);
    } else {
      visual = await loadCadWingVisual(spec as FixedWingSpec, baseUrl, abort.signal);
    }
    if (abort.signal.aborted) {
      visual.dispose();
      return;
    }
    this.vehicleVisual = visual;
    this.scene.add(visual.group);
  }

  snapCamera(): void {
    this.needsCameraSnap = true;
  }

  focusZone(focusEnu: Vec3): void {
    if (!this.orbit) return;
    const [fx, fy, fz] = enuToThree(focusEnu);
    this.orbit.target.set(fx, fy, fz);
    this.camera.position.set(fx + 26, fy + 24, fz + 28);
    this.orbit.update();
    this.needsCameraSnap = false;
  }

  setCameraMode(mode: CameraMode, focusEnu?: Vec3): void {
    this.cameraMode = mode;
    if (this.orbit) {
      this.orbit.enabled = mode !== 'fpv';
      this.orbit.enablePan = mode === 'free' || mode === 'map';
      this.orbit.maxPolarAngle = mode === 'map' ? Math.PI * 0.45 : Math.PI * 0.49;
    }
    if (mode === 'fpv' && this.activeSpec) {
      this.camera.fov = this.activeSpec.cameraFovDeg;
      this.camera.updateProjectionMatrix();
    } else {
      this.camera.fov = 56;
      this.camera.updateProjectionMatrix();
    }

    if (mode === 'map') {
      const fx = focusEnu ? enuToThree(focusEnu)[0] : 0;
      const fz = focusEnu ? enuToThree(focusEnu)[2] : 0;
      this.camera.position.set(fx, 155, fz + 45);
      if (this.orbit) {
        this.orbit.target.set(fx, 4, fz);
        this.orbit.update();
      }
      this.needsCameraSnap = false;
    } else if (mode === 'follow') {
      this.needsCameraSnap = true;
    }
    this.updateCursor();
  }

  setEditTool(tool: EditTool): void {
    this.editTool = tool;
    this.updateCursor();
  }

  private updateCursor(): void {
    if (!this.renderer) return;
    if (this.editTool === 'fly_to' || this.editTool === 'add_waypoint' || this.editTool === 'add_obstacle') {
      this.renderer.domElement.style.cursor = 'crosshair';
    } else if (this.cameraMode !== 'fpv') {
      this.renderer.domElement.style.cursor = this.draggingWpId ? 'grabbing' : 'grab';
    } else {
      this.renderer.domElement.style.cursor = 'default';
    }
  }

  setPlannedPolyline(pointsEnu: readonly Vec3[]): void {
    this.overlays.setPlannedPolyline(pointsEnu);
  }

  setMissionMarkers(
    waypoints: readonly Waypoint[],
    obstacles: readonly Obstacle[],
    selectedWaypointId: string | null,
    emphasizeWaypoints: boolean,
  ): void {
    this.overlays.setMissionMarkers(
      waypoints,
      obstacles,
      selectedWaypointId,
      (x, y) => terrainHeightAt('open_world', x, y),
      emphasizeWaypoints,
    );
  }

  clearTrail(): void {
    this.overlays.clearTrail();
  }

  private visualScaleFor(spec: AirframeSpec): number {
    if (this.cameraMode === 'fpv') return 1.0;
    if (spec.id === 'ak_w2_mk1') return 3.6;
    if (spec.id === 'ak_w1_mk1') return 2.4;
    return 2.4;
  }

  private applyPoseToObject(
    obj: THREE.Object3D,
    posEnu: Vec3,
    quat: Quat,
    frame: 'flu' | 'frd',
    scale: number,
  ): void {
    const [tx, ty, tz] = enuToThree(posEnu);
    obj.position.set(tx, ty, tz);
    const M = bodyQuatToThreeMat3(quat, frame);
    const m4 = new THREE.Matrix4().set(
      M[0], M[1], M[2], 0,
      M[3], M[4], M[5], 0,
      M[6], M[7], M[8], 0,
      0, 0, 0, 1,
    );
    obj.quaternion.setFromRotationMatrix(m4);
    obj.scale.setScalar(scale);
  }

  renderFrame(params: {
    state: SimState;
    spec: AirframeSpec;
    dtReal: number;
    tWallSec: number;
    windSpeed: number;
    windDirDeg: number;
    vectors: PhysicsVectors;
    debug?: ControllerDebugOverlay;
    showDebug: boolean;
    showXRay: boolean;
    ghostPose: { position: Vec3; quat: Quat } | null;
  }): void {
    const {
      state,
      spec,
      dtReal,
      tWallSec,
      windSpeed,
      windDirDeg,
      vectors,
      debug,
      showDebug,
      showXRay,
      ghostPose,
    } = params;
    const visScale = this.visualScaleFor(spec);

    this.env?.update(tWallSec, windSpeed, windDirDeg);
    this.overlays.animateBeacon(tWallSec);

    if (this.vehicleVisual) {
      this.vehicleVisual.group.visible = this.cameraMode !== 'fpv';
      this.applyPoseToObject(this.vehicleVisual.group, state.position, state.quat, spec.frame, visScale);

      for (let i = 0; i < this.vehicleVisual.rotors.length; i++) {
        const out = state.motorOutputs[i] ?? 0.2;
        const spin = this.vehicleVisual.rotorSpins[i] ?? 1;
        this.vehicleVisual.rotors[i]!.rotateY(spin * (18 + out * 95) * dtReal);
        const disc = this.vehicleVisual.rotorDiscs[i];
        if (disc) {
          (disc.material as THREE.MeshBasicMaterial).opacity = 0.06 + out * 0.22;
        }
      }

      if (this.vehicleVisual.elevonPivots) {
        const [lPivot, rPivot] = this.vehicleVisual.elevonPivots;
        if (lPivot) lPivot.rotation.x = state.elevonsRad[0];
        if (rPivot) rPivot.rotation.x = state.elevonsRad[1];
      }
    }

    if (ghostPose) {
      this.overlays.ghostGroup.visible = true;
      this.applyPoseToObject(this.overlays.ghostGroup, ghostPose.position, ghostPose.quat, spec.frame, visScale);
    } else {
      this.overlays.ghostGroup.visible = false;
    }

    this.overlays.pushTrailPoint(state.position);
    this.overlays.updateControllerDebug(debug, showDebug);
    this.overlays.updateXRayVectors(state.position, vectors, showXRay, visScale);

    const [tx, ty, tz] = enuToThree(state.position);
    const M = bodyQuatToThreeMat3(state.quat, spec.frame);
    const m4 = new THREE.Matrix4().set(
      M[0], M[1], M[2], 0,
      M[3], M[4], M[5], 0,
      M[6], M[7], M[8], 0,
      0, 0, 0, 1,
    );
    const vehQuat = new THREE.Quaternion().setFromRotationMatrix(m4);
    const vehPos = new THREE.Vector3(tx, ty, tz);

    if (this.cameraMode === 'fpv') {
      const camLocal = new THREE.Vector3(
        ...toThreeCoords(spec.cameraPosM[0], spec.cameraPosM[1], spec.cameraPosM[2], spec.frame),
      );
      camLocal.applyQuaternion(vehQuat);
      this.camera.position.set(tx + camLocal.x, ty + camLocal.y, tz + camLocal.z);
      const uptilt =
        spec.kind === 'multirotor' ? ((spec as MultirotorSpec).cameraUptiltDeg * Math.PI) / 180 : 0;
      const qTilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), uptilt);
      this.camera.quaternion.copy(vehQuat).multiply(qTilt);
    } else if (this.cameraMode === 'follow' && this.orbit) {
      if (this.needsCameraSnap) {
        this.needsCameraSnap = false;
        const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(vehQuat);
        const horizFwd = new THREE.Vector3(forward.x, 0, forward.z);
        if (horizFwd.lengthSq() < 0.04) horizFwd.set(0, 0, -1);
        else horizFwd.normalize();
        const side = new THREE.Vector3(-horizFwd.z, 0, horizFwd.x);
        const backDist = spec.kind === 'fixed_wing' ? 7.8 : 6.4;
        const upDist = spec.kind === 'fixed_wing' ? 2.8 : 2.6;
        this.orbit.target.copy(vehPos);
        this.camera.position.set(
          tx - horizFwd.x * backDist + side.x * (backDist * 0.35),
          Math.max(terrainHeightAt('open_world', state.position[0], state.position[1]) + 1.0, ty + upDist),
          tz - horizFwd.z * backDist + side.z * (backDist * 0.35),
        );
        this.lastVehPos.copy(vehPos);
        this.orbit.update();
      } else {
        // Pure zero-fight Follow-Orbit: translates cleanly with the aircraft while 100% preserving user orbit & zoom!
        const delta = vehPos.clone().sub(this.lastVehPos);
        this.lastVehPos.copy(vehPos);
        this.orbit.target.copy(vehPos);
        this.camera.position.add(delta);

        // Keep camera cleanly above terrain surface
        const camEnu = threeToEnu([this.camera.position.x, this.camera.position.y, this.camera.position.z]);
        const minCamY = terrainHeightAt('open_world', camEnu[0], camEnu[1]) + 0.8;
        if (this.camera.position.y < minCamY) this.camera.position.y = minCamY;
        this.orbit.update();
      }
    } else if ((this.cameraMode === 'free' || this.cameraMode === 'map') && this.orbit) {
      this.orbit.update();
    }

    this.renderer?.render(this.scene, this.camera);
  }

  private updatePointer(ev: PointerEvent): void {
    if (!this.renderer) return;
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointerNdc.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointerNdc.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
  }

  /**
   * Accurate ray-march against the analytic 600 m terrain heightfield so clicking
   * on a mountain slope, valley floor, or lake picks the exact 3D coordinate.
   */
  private raycastTerrain(): Vec3 | null {
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const origin = this.raycaster.ray.origin;
    const dir = this.raycaster.ray.direction;

    let prevT = 1.0;
    let prevDiff = origin.y + dir.y * prevT - terrainHeightAt('open_world', origin.x + dir.x * prevT, -(origin.z + dir.z * prevT));
    const maxDist = 520;
    const step = 3.0;

    for (let t = prevT + step; t <= maxDist; t += step) {
      const px = origin.x + dir.x * t;
      const py = origin.y + dir.y * t;
      const pz = origin.z + dir.z * t;
      const h = terrainHeightAt('open_world', px, -pz);
      const diff = py - h;
      if (diff <= 0) {
        // Binary refine intersection
        let lo = prevT;
        let hi = t;
        for (let iter = 0; iter < 8; iter++) {
          const mid = 0.5 * (lo + hi);
          const mx = origin.x + dir.x * mid;
          const my = origin.y + dir.y * mid;
          const mz = origin.z + dir.z * mid;
          if (my - terrainHeightAt('open_world', mx, -mz) > 0) lo = mid;
          else hi = mid;
        }
        const hitT = 0.5 * (lo + hi);
        const hx = Math.max(-WORLD_HALF_EXTENT + 15, Math.min(WORLD_HALF_EXTENT - 15, origin.x + dir.x * hitT));
        const hz = Math.max(-WORLD_HALF_EXTENT + 15, Math.min(WORLD_HALF_EXTENT - 15, origin.z + dir.z * hitT));
        const groundZ = terrainHeightAt('open_world', hx, -hz);
        return [hx, -hz, groundZ];
      }
      prevT = t;
      prevDiff = diff;
    }
    void prevDiff;
    return null;
  }

  private raycastPlaneY(planeY: number): Vec3 | null {
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -planeY);
    const hit = new THREE.Vector3();
    if (!this.raycaster.ray.intersectPlane(plane, hit)) return null;
    return threeToEnu([hit.x, hit.y, hit.z]);
  }

  private onContextMenu = (ev: MouseEvent): void => {
    ev.preventDefault();
  };

  private onDoubleClick = (): void => {
    if (this.editTool === 'none' && this.cameraMode !== 'fpv') {
      this.cameraMode = 'follow';
      if (this.orbit) this.orbit.enabled = true;
      this.snapCamera();
    }
  };

  private onPointerDown = (ev: PointerEvent): void => {
    this.pointerDownClient = [ev.clientX, ev.clientY];
    this.pointerDownButton = ev.button;

    if (ev.button !== 0 || this.editTool === 'none' || this.editTool === 'fly_to') return;

    this.updatePointer(ev);
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const wpHits = this.raycaster.intersectObjects(this.overlays.waypointGroup.children, false);
    const hitWp = wpHits.find((h) => h.object.userData?.waypointId);
    if (hitWp) {
      const id = String(hitWp.object.userData.waypointId);
      this.callbacks.onSelectWaypoint?.(id);
      if (this.editTool === 'drag_waypoint' || this.editTool === 'add_waypoint') {
        this.draggingWpId = id;
        this.dragPlaneY = hitWp.object.position.y;
        if (this.orbit) this.orbit.enabled = false;
        this.updateCursor();
      }
    }
  };

  private onPointerMove = (ev: PointerEvent): void => {
    if (!this.draggingWpId) return;
    this.updatePointer(ev);
    const hitEnu = this.raycastPlaneY(this.dragPlaneY);
    if (!hitEnu) return;
    const gH = terrainHeightAt('open_world', hitEnu[0], hitEnu[1]);
    this.callbacks.onMoveWaypoint?.(this.draggingWpId, [
      Number(hitEnu[0].toFixed(1)),
      Number(hitEnu[1].toFixed(1)),
      Number(Math.max(gH + 2.5, this.dragPlaneY).toFixed(1)),
    ]);
  };

  private onPointerUp = (ev: PointerEvent): void => {
    if (this.draggingWpId) {
      this.draggingWpId = null;
      if (this.orbit) this.orbit.enabled = this.cameraMode !== 'fpv';
      this.updateCursor();
      this.pointerDownClient = null;
      return;
    }

    if (!this.pointerDownClient) return;
    const dist = Math.hypot(
      ev.clientX - this.pointerDownClient[0],
      ev.clientY - this.pointerDownClient[1],
    );
    const btn = this.pointerDownButton;
    this.pointerDownClient = null;
    if (dist >= 6) return; // It was an orbit/pan drag, not a click!

    this.updatePointer(ev);
    const hit = this.raycastTerrain();
    if (!hit) return;

    const flightAgl = this.activeSpec?.kind === 'fixed_wing' ? 14.0 : 5.5;
    const targetEnu: Vec3 = [
      Number(hit[0].toFixed(1)),
      Number(hit[1].toFixed(1)),
      Number((hit[2] + flightAgl).toFixed(1)),
    ];

    // Right-click anywhere OR left-click in fly_to mode -> instant "Fly Here!" with A* avoidance
    if (btn === 2 || (btn === 0 && this.editTool === 'fly_to')) {
      this.callbacks.onFlyToPoint?.(targetEnu);
      return;
    }

    if (btn === 0 && this.editTool === 'add_waypoint') {
      this.callbacks.onAddWaypoint?.(targetEnu);
    } else if (btn === 0 && this.editTool === 'add_obstacle') {
      this.callbacks.onAddObstacle?.([Number(hit[0].toFixed(1)), Number(hit[1].toFixed(1))]);
    }
  };

  resize(): void {
    if (!this.renderer) return;
    const w = Math.max(1, this.container.clientWidth);
    const h = Math.max(1, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  dispose(): void {
    this.vehicleAbort?.abort();
    this.resizeObserver?.disconnect();
    if (this.renderer) {
      this.renderer.domElement.removeEventListener('pointerdown', this.onPointerDown);
      this.renderer.domElement.removeEventListener('pointermove', this.onPointerMove);
      this.renderer.domElement.removeEventListener('pointerup', this.onPointerUp);
      this.renderer.domElement.removeEventListener('dblclick', this.onDoubleClick);
      this.renderer.domElement.removeEventListener('contextmenu', this.onContextMenu);
      this.renderer.dispose();
      this.renderer.domElement.remove();
    }
    this.orbit?.dispose();
    this.vehicleVisual?.dispose();
    this.env?.dispose();
    this.envTex?.dispose();
  }
}
