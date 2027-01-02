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
  type BuiltSceneEnvironment,
  type SceneId,
} from './terrain';

export type CameraMode = 'chase' | 'fpv' | 'orbit' | 'plan';
export type EditTool = 'none' | 'add_waypoint' | 'add_obstacle' | 'drag_waypoint';

export interface ViewportCallbacks {
  onAddWaypoint?: (posEnu: Vec3) => void;
  onAddObstacle?: (centerXy: [number, number]) => void;
  onMoveWaypoint?: (id: string, posEnu: Vec3) => void;
  onSelectWaypoint?: (id: string | null) => void;
}

const NO_WEBGL = typeof navigator !== 'undefined' && /jsdom/i.test(navigator.userAgent);

/**
 * Full-viewport Three.js WebGL simulation renderer with:
 * - CAD wing loader (`twin_1104`, `single_2205`) + procedural 5" FPV quad
 * - 4 camera modes: Chase, FPV, Orbit, Top-Down Plan
 * - Interactive 3D click-to-place & drag for waypoints and obstacles
 * - X-Ray physics vectors, ghost aircraft, NMPC/MPPI/L1 overlays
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
  private activeSceneId: SceneId = 'race_arena';
  private cameraMode: CameraMode = 'chase';
  private editTool: EditTool = 'none';
  private darkMode = true;

  private chasePos = new THREE.Vector3(0, 6, 10);
  private chaseLook = new THREE.Vector3(0, 2, 0);
  private raycaster = new THREE.Raycaster();
  private pointerNdc = new THREE.Vector2();
  private draggingWpId: string | null = null;
  private dragPlaneY = 3.5;

  private resizeObserver: ResizeObserver | null = null;
  private envTex: THREE.Texture | null = null;

  constructor(container: HTMLElement, callbacks: ViewportCallbacks = {}) {
    this.container = container;
    this.callbacks = callbacks;

    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    this.camera = new THREE.PerspectiveCamera(62, w / h, 0.08, 700);
    this.camera.position.set(0, 8, 12);

    this.scene.add(this.overlays.root);
    this.setupLighting();

    if (!NO_WEBGL) {
      const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(w, h);
      renderer.shadowMap.enabled = true;
      renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.08;
      container.appendChild(renderer.domElement);
      this.renderer = renderer;

      const pmrem = new THREE.PMREMGenerator(renderer);
      this.envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
      this.scene.environment = this.envTex;
      pmrem.dispose();

      this.orbit = new OrbitControls(this.camera, renderer.domElement);
      this.orbit.enableDamping = true;
      this.orbit.dampingFactor = 0.08;
      this.orbit.maxDistance = 260;
      this.orbit.enabled = false;

      renderer.domElement.addEventListener('pointerdown', this.onPointerDown);
      renderer.domElement.addEventListener('pointermove', this.onPointerMove);
      renderer.domElement.addEventListener('pointerup', this.onPointerUp);

      this.resizeObserver = new ResizeObserver(() => this.resize());
      this.resizeObserver.observe(container);
    }
  }

  private setupLighting(): void {
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x334155, 0.95);
    hemi.position.set(0, 80, 0);
    this.scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xfff7ed, 1.85);
    sun.position.set(45, 75, 35);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    sun.shadow.camera.near = 5;
    sun.shadow.camera.far = 220;
    const d = 55;
    sun.shadow.camera.left = -d;
    sun.shadow.camera.right = d;
    sun.shadow.camera.top = d;
    sun.shadow.camera.bottom = -d;
    sun.shadow.bias = -0.0005;
    this.scene.add(sun);

    const rim = new THREE.DirectionalLight(0x93c5fd, 0.55);
    rim.position.set(-40, 25, -35);
    this.scene.add(rim);
  }

  setDarkMode(dark: boolean): void {
    this.darkMode = dark;
    this.scene.fog = new THREE.FogExp2(
      this.activeSceneId === 'alpine_valley'
        ? dark ? 0x1c2f42 : 0xaad0ea
        : dark ? 0x151e2b : 0xc6ddf0,
      this.activeSceneId === 'alpine_valley' ? 0.0024 : 0.0038,
    );
  }

  setSceneEnvironment(sceneId: SceneId, gates: readonly GateSpec[]): void {
    this.activeSceneId = sceneId;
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

  async setVehicle(spec: AirframeSpec, baseUrl: string): Promise<void> {
    this.activeSpec = spec;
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

  setCameraMode(mode: CameraMode, focusEnu?: Vec3): void {
    this.cameraMode = mode;
    if (this.orbit) {
      this.orbit.enabled = mode === 'orbit' || mode === 'plan';
    }
    if (mode === 'fpv' && this.activeSpec) {
      this.camera.fov = this.activeSpec.cameraFovDeg;
      this.camera.updateProjectionMatrix();
    } else {
      this.camera.fov = 60;
      this.camera.updateProjectionMatrix();
    }

    if (mode === 'plan') {
      const span = this.activeSceneId === 'alpine_valley' ? 175 : 58;
      this.camera.position.set(0, span, 0.01);
      this.camera.lookAt(0, 0, 0);
      if (this.orbit) {
        this.orbit.target.set(0, 0, 0);
        this.orbit.update();
      }
    } else if (mode === 'orbit' && focusEnu && this.orbit) {
      const [fx, fy, fz] = enuToThree(focusEnu);
      this.orbit.target.set(fx, fy, fz);
      const dist = this.activeSpec?.kind === 'fixed_wing' ? 7 : 4.5;
      this.camera.position.set(fx + dist, fy + dist * 0.55, fz + dist);
      this.orbit.update();
    }
  }

  setEditTool(tool: EditTool): void {
    this.editTool = tool;
    if (this.renderer) {
      this.renderer.domElement.style.cursor =
        tool === 'add_waypoint' || tool === 'add_obstacle'
          ? 'crosshair'
          : tool === 'drag_waypoint'
            ? 'grab'
            : 'default';
    }
  }

  setPlannedPolyline(pointsEnu: readonly Vec3[]): void {
    this.overlays.setPlannedPolyline(pointsEnu);
  }

  setMissionMarkers(
    waypoints: readonly Waypoint[],
    obstacles: readonly Obstacle[],
    selectedWaypointId: string | null,
  ): void {
    this.overlays.setMissionMarkers(
      waypoints,
      obstacles,
      selectedWaypointId,
      (x, y) => terrainHeightAt(this.activeSceneId, x, y),
    );
  }

  clearTrail(): void {
    this.overlays.clearTrail();
  }

  private visualScaleFor(spec: AirframeSpec): number {
    if (this.cameraMode === 'fpv') return 1.0;
    if (spec.id === 'ak_w2_mk1') return 3.2;
    if (spec.id === 'ak_w1_mk1') return 2.2;
    return 2.1;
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
    vectors: PhysicsVectors;
    debug?: ControllerDebugOverlay;
    showDebug: boolean;
    showXRay: boolean;
    ghostPose: { position: Vec3; quat: Quat } | null;
  }): void {
    const { state, spec, dtReal, vectors, debug, showDebug, showXRay, ghostPose } = params;
    const visScale = this.visualScaleFor(spec);

    // Update main aircraft pose & animated surfaces
    if (this.vehicleVisual) {
      this.vehicleVisual.group.visible = this.cameraMode !== 'fpv';
      this.applyPoseToObject(this.vehicleVisual.group, state.position, state.quat, spec.frame, visScale);

      // Spin propellers proportionally to motor outputs
      for (let i = 0; i < this.vehicleVisual.rotors.length; i++) {
        const out = state.motorOutputs[i] ?? 0.2;
        const spin = this.vehicleVisual.rotorSpins[i] ?? 1;
        const radPerSec = 18 + out * 95;
        this.vehicleVisual.rotors[i]!.rotateY(spin * radPerSec * dtReal);
        const disc = this.vehicleVisual.rotorDiscs[i];
        if (disc) {
          (disc.material as THREE.MeshBasicMaterial).opacity = 0.06 + out * 0.22;
        }
      }

      // Articulate CAD wing elevons
      if (this.vehicleVisual.elevonPivots) {
        const [lPivot, rPivot] = this.vehicleVisual.elevonPivots;
        if (lPivot) lPivot.rotation.x = state.elevonsRad[0];
        if (rPivot) rPivot.rotation.x = state.elevonsRad[1];
      }
    }

    // Ghost replay vehicle
    if (ghostPose) {
      this.overlays.ghostGroup.visible = true;
      this.applyPoseToObject(this.overlays.ghostGroup, ghostPose.position, ghostPose.quat, spec.frame, visScale);
    } else {
      this.overlays.ghostGroup.visible = false;
    }

    // Trail & dynamic overlays
    this.overlays.pushTrailPoint(state.position);
    this.overlays.updateControllerDebug(debug, showDebug);
    this.overlays.updateXRayVectors(state.position, vectors, showXRay, visScale);

    // Update camera
    const [tx, ty, tz] = enuToThree(state.position);
    const M = bodyQuatToThreeMat3(state.quat, spec.frame);
    const m4 = new THREE.Matrix4().set(
      M[0], M[1], M[2], 0,
      M[3], M[4], M[5], 0,
      M[6], M[7], M[8], 0,
      0, 0, 0, 1,
    );
    const vehQuat = new THREE.Quaternion().setFromRotationMatrix(m4);

    if (this.cameraMode === 'fpv') {
      const camLocal = new THREE.Vector3(
        ...toThreeCoords(spec.cameraPosM[0], spec.cameraPosM[1], spec.cameraPosM[2], spec.frame),
      );
      camLocal.applyQuaternion(vehQuat);
      this.camera.position.set(tx + camLocal.x, ty + camLocal.y, tz + camLocal.z);
      const uptilt = spec.kind === 'multirotor' ? ((spec as MultirotorSpec).cameraUptiltDeg * Math.PI) / 180 : 0;
      const qTilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), uptilt);
      this.camera.quaternion.copy(vehQuat).multiply(qTilt);
    } else if (this.cameraMode === 'chase') {
      // Smooth spring-damped chase camera behind aircraft nose/velocity
      const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(vehQuat);
      const horizFwd = new THREE.Vector3(forward.x, 0, forward.z);
      if (horizFwd.lengthSq() < 0.04) horizFwd.set(0, 0, -1);
      else horizFwd.normalize();

      const backDist = spec.kind === 'fixed_wing' ? 7.5 : 4.6;
      const upDist = spec.kind === 'fixed_wing' ? 2.4 : 1.9;
      const desiredPos = new THREE.Vector3(
        tx - horizFwd.x * backDist,
        Math.max(terrainHeightAt(this.activeSceneId, state.position[0], state.position[1]) + 0.8, ty + upDist),
        tz - horizFwd.z * backDist,
      );
      const desiredLook = new THREE.Vector3(
        tx + horizFwd.x * 2.5,
        ty + 0.25,
        tz + horizFwd.z * 2.5,
      );
      const alpha = 1 - Math.exp(-7.5 * Math.min(0.05, dtReal));
      this.chasePos.lerp(desiredPos, alpha);
      this.chaseLook.lerp(desiredLook, alpha);
      this.camera.position.copy(this.chasePos);
      this.camera.lookAt(this.chaseLook);
    } else if (this.cameraMode === 'orbit' && this.orbit) {
      const target = new THREE.Vector3(tx, ty, tz);
      const delta = target.clone().sub(this.orbit.target);
      this.orbit.target.copy(target);
      this.camera.position.add(delta);
      this.orbit.update();
    } else if (this.cameraMode === 'plan' && this.orbit) {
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

  private raycastPlaneY(planeY: number): Vec3 | null {
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -planeY);
    const hit = new THREE.Vector3();
    if (!this.raycaster.ray.intersectPlane(plane, hit)) return null;
    const enu = threeToEnu([hit.x, hit.y, hit.z]);
    return enu;
  }

  private onPointerDown = (ev: PointerEvent): void => {
    if (ev.button !== 0 || this.editTool === 'none') return;
    this.updatePointer(ev);
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);

    // Check if user clicked an existing waypoint sphere
    const wpHits = this.raycaster.intersectObjects(this.overlays.waypointGroup.children, false);
    const hitWp = wpHits.find((h) => h.object.userData?.waypointId);
    if (hitWp) {
      const id = String(hitWp.object.userData.waypointId);
      this.callbacks.onSelectWaypoint?.(id);
      if (this.editTool === 'drag_waypoint' || this.editTool === 'add_waypoint') {
        this.draggingWpId = id;
        this.dragPlaneY = hitWp.object.position.y;
        if (this.orbit) this.orbit.enabled = false;
      }
      return;
    }

    const defaultAlt = this.activeSceneId === 'alpine_valley' ? 36 : 3.5;
    const hitEnu = this.raycastPlaneY(defaultAlt);
    if (!hitEnu) return;

    if (this.editTool === 'add_waypoint') {
      const gH = terrainHeightAt(this.activeSceneId, hitEnu[0], hitEnu[1]);
      const z = Math.max(gH + 2.5, defaultAlt);
      this.callbacks.onAddWaypoint?.([
        Number(hitEnu[0].toFixed(1)),
        Number(hitEnu[1].toFixed(1)),
        Number(z.toFixed(1)),
      ]);
    } else if (this.editTool === 'add_obstacle') {
      const hitGround = this.raycastPlaneY(0);
      if (hitGround) {
        this.callbacks.onAddObstacle?.([
          Number(hitGround[0].toFixed(1)),
          Number(hitGround[1].toFixed(1)),
        ]);
      }
    }
  };

  private onPointerMove = (ev: PointerEvent): void => {
    if (!this.draggingWpId) return;
    this.updatePointer(ev);
    const hitEnu = this.raycastPlaneY(this.dragPlaneY);
    if (!hitEnu) return;
    const gH = terrainHeightAt(this.activeSceneId, hitEnu[0], hitEnu[1]);
    this.callbacks.onMoveWaypoint?.(this.draggingWpId, [
      Number(hitEnu[0].toFixed(1)),
      Number(hitEnu[1].toFixed(1)),
      Number(Math.max(gH + 1.5, this.dragPlaneY).toFixed(1)),
    ]);
  };

  private onPointerUp = (): void => {
    if (this.draggingWpId) {
      this.draggingWpId = null;
      if (this.orbit) {
        this.orbit.enabled = this.cameraMode === 'orbit' || this.cameraMode === 'plan';
      }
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
      this.renderer.dispose();
      this.renderer.domElement.remove();
    }
    this.orbit?.dispose();
    this.vehicleVisual?.dispose();
    this.env?.dispose();
    this.envTex?.dispose();
  }
}
