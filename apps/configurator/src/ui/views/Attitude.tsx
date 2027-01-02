import { Button, Tag } from '@blueprintjs/core';
import { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { LiveView } from '../../session/types';
import { motorLevel } from '../units';
import { AIRFRAME_NAMES, buildAirframe, type AirframeModel } from './airframes';
import { disposeTexture, loadCadAirframe } from './cad-airframes';

/**
 * The attitude, drawn three ways: the airframe in 3D, a horizon and heading
 * instrument, and the numbers. All three come from the same STATUS reading —
 * the view never integrates or predicts, it only eases the model toward the
 * last angles the board reported, so a frozen board looks frozen.
 *
 * While this view is on screen the session polls STATUS at 20 Hz
 * (`watchAttitude`); it drops back to its normal rate when the view closes.
 */

const DEG = Math.PI / 180;

/** STATUS carries each motor output as one byte, 0 to 254 (main.c scales by 254). */

/** jsdom (the unit tests' browser) has no canvas or WebGL and logs an error for
 *  every attempt; the views draw nothing there instead. */
const NO_CANVAS = typeof navigator !== 'undefined' && /jsdom/i.test(navigator.userAgent);
const TRACE_SECONDS = 10;

interface Sample {
  readonly t: number;
  readonly roll: number;
  readonly pitch: number;
  readonly yaw: number;
}

export interface AttitudeModelInfo {
  readonly label: string;
  readonly source: 'cad' | 'fallback';
}

export interface DemoAirframePreset {
  readonly airframe: number;
  readonly name: string;
  readonly detail: string;
}

export const DEMO_AIRFRAME_PRESETS: readonly DemoAirframePreset[] = [
  { airframe: 0, name: 'AK Q5 Mk1', detail: '5" quad (Quad X, airframe 0)' },
  { airframe: 1, name: 'AK W2 Mk1', detail: 'Twin flying wing (airframe 1)' },
  { airframe: 7, name: 'AK W1 Mk1', detail: 'Single flying wing (airframe 7)' },
];

export interface ViewportThemePalette {
  readonly id: 'modern-dark' | 'modern-light' | 'classic';
  readonly hemisphereSky: number;
  readonly hemisphereGround: number;
  readonly hemisphereIntensity: number;
  readonly keyColor: number;
  readonly keyIntensity: number;
  readonly fillColor: number;
  readonly fillIntensity: number;
  readonly rimColor: number;
  readonly rimIntensity: number;
  readonly environmentIntensity: number;
  readonly gridCenter: number;
  readonly gridMinor: number;
  readonly gridOpacity: number;
  readonly northColor: number;
  readonly shadowOpacity: number;
}

export function fallbackModelLabel(airframe: number | null): string {
  if (airframe === null) return 'Airframe unknown — drawn as a quad X';
  return AIRFRAME_NAMES[airframe] ?? `Airframe ${airframe}`;
}

export function viewportThemePalette(themeAttr: string | undefined): ViewportThemePalette {
  const tokens = new Set((themeAttr ?? 'modern').trim().split(/\s+/).filter(Boolean));
  if (tokens.has('classic') || tokens.has('og')) {
    return {
      id: 'classic',
      hemisphereSky: 0xf4f7fc,
      hemisphereGround: 0x353c47,
      hemisphereIntensity: 0.75,
      keyColor: 0xffffff,
      keyIntensity: 2.0,
      fillColor: 0xdce7f7,
      fillIntensity: 0.65,
      rimColor: 0x94bfff,
      rimIntensity: 1.65,
      environmentIntensity: 0.8,
      gridCenter: 0x76869b,
      gridMinor: 0x424b58,
      gridOpacity: 0.55,
      northColor: 0xbd6bbd,
      shadowOpacity: 0.55,
    };
  }
  if (tokens.has('light')) {
    return {
      id: 'modern-light',
      hemisphereSky: 0xffffff,
      hemisphereGround: 0x808c9e,
      hemisphereIntensity: 0.72,
      keyColor: 0xffffff,
      keyIntensity: 1.95,
      fillColor: 0xe3ecfa,
      fillIntensity: 0.45,
      rimColor: 0x6ea3e6,
      rimIntensity: 1.15,
      environmentIntensity: 0.72,
      gridCenter: 0x5c6878,
      gridMinor: 0x9aa6b5,
      gridOpacity: 0.52,
      northColor: 0x8a3a8a,
      shadowOpacity: 0.34,
    };
  }
  return {
    id: 'modern-dark',
    hemisphereSky: 0xf2f6ff,
    hemisphereGround: 0x323a48,
    hemisphereIntensity: 0.75,
    keyColor: 0xffffff,
    keyIntensity: 2.1,
    fillColor: 0xd6e6ff,
    fillIntensity: 0.7,
    rimColor: 0x8fc0ff,
    rimIntensity: 1.8,
    environmentIntensity: 0.85,
    gridCenter: 0x73849c,
    gridMinor: 0x3d4654,
    gridOpacity: 0.52,
    northColor: 0xdd9fdd,
    shadowOpacity: 0.58,
  };
}

export function AttitudeView({
  live,
  airframe,
  onWatch,
  onSelectDemoAirframe,
  demoSwitchDisabled = false,
  demoSwitchReason,
}: {
  live: LiveView;
  airframe: number | null;
  onWatch: (on: boolean) => void;
  /** Provided only when connected to the built-in Demo board. */
  onSelectDemoAirframe?: (airframe: number) => void;
  demoSwitchDisabled?: boolean;
  demoSwitchReason?: string;
}) {
  const status = live.status;
  const [yawZero, setYawZero] = useState(0);
  const [followHeading, setFollowHeading] = useState(false);
  /** Spins the props on screen only; nothing is sent to the board. */
  const [spinPreview, setSpinPreview] = useState(false);
  const [modelInfo, setModelInfo] = useState<AttitudeModelInfo>(() => ({
    label: fallbackModelLabel(airframe),
    source: 'fallback',
  }));

  useEffect(() => {
    setModelInfo({ label: fallbackModelLabel(airframe), source: 'fallback' });
  }, [airframe]);

  useEffect(() => {
    onWatch(true);
    return () => onWatch(false);
  }, [onWatch]);

  const roll = status?.rollDeg ?? 0;
  const pitch = status?.pitchDeg ?? 0;
  const yaw = wrap360((status?.yawDeg ?? 0) - yawZero);

  // The trace keeps its own history: a ring of the readings this view saw.
  const trace = useRef<Sample[]>([]);
  const lastStatus = useRef<unknown>(null);
  if (status !== null && status !== lastStatus.current) {
    lastStatus.current = status;
    const now = performance.now() / 1000;
    trace.current.push({ t: now, roll, pitch, yaw: wrap180(yaw) });
    while (trace.current.length > 0 && now - trace.current[0]!.t > TRACE_SECONDS) trace.current.shift();
  }

  const motors = status?.motors ?? [];

  return (
    <div className="attitude">
      <div className="viewport">
        <Scene
          roll={roll}
          pitch={pitch}
          yaw={followHeading ? 0 : yaw}
          airframe={airframe}
          motors={motors}
          spinPreview={spinPreview}
          onModelChange={setModelInfo}
        />
        <div className="viewport-hud">
          <div className="viewport-hud-status">
            <Tag intent={live.stale || status === null ? 'warning' : 'success'} minimal round>
              {status === null ? 'No attitude yet' : live.stale ? 'Board stopped answering' : 'Live, 20 Hz'}
            </Tag>
            <Tag
              minimal
              round
              className="viewport-model"
              data-model-source={modelInfo.source}
              title={
                modelInfo.source === 'cad'
                  ? `Active 3D model: ${modelInfo.label} (CAD mesh)`
                  : `Active 3D model: ${modelInfo.label} (procedural model)`
              }
            >
              {modelInfo.label}
            </Tag>
          </div>
          {onSelectDemoAirframe !== undefined && (
            <div className="viewport-demo-switcher" role="group" aria-label="Demo airframe preview">
              <span className="viewport-demo-label">Demo airframe</span>
              <div className="viewport-demo-options">
                {DEMO_AIRFRAME_PRESETS.map((preset) => {
                  const active = airframe === preset.airframe;
                  return (
                    <Button
                      key={preset.airframe}
                      type="button"
                      small
                      minimal
                      active={active}
                      aria-pressed={active}
                      disabled={demoSwitchDisabled}
                      title={
                        demoSwitchDisabled && demoSwitchReason !== undefined
                          ? demoSwitchReason
                          : `Preview ${preset.name} — ${preset.detail}`
                      }
                      onClick={() => onSelectDemoAirframe(preset.airframe)}
                    >
                      {preset.name}
                    </Button>
                  );
                })}
              </div>
            </div>
          )}
        </div>
        <div className="viewport-tools">
          <Button type="button" icon="locate" onClick={() => setYawZero(status?.yawDeg ?? 0)} disabled={status === null}>
            Zero heading
          </Button>
          <Button type="button" icon="compass" active={followHeading} aria-pressed={followHeading} onClick={() => setFollowHeading((on) => !on)}>
            {followHeading ? 'Showing roll and pitch only' : 'Hide heading'}
          </Button>
          <Button
            type="button"
            icon="refresh"
            active={spinPreview}
            aria-pressed={spinPreview}
            onClick={() => setSpinPreview((on) => !on)}
            title="Spin the props on screen to check their direction. Nothing is sent to the board."
          >
            Spin props
          </Button>
        </div>
      </div>

      <aside className="instruments">
        <Horizon roll={roll} pitch={pitch} heading={yaw} />
        <div className="readouts">
          <Readout label="Roll" value={roll} unit="°" hint="right wing down is positive" />
          <Readout label="Pitch" value={pitch} unit="°" hint="nose up is positive" />
          <Readout label="Heading" value={yaw} unit="°" hint={yawZero === 0 ? 'as the board reports it' : 'relative to the zero you set'} />
        </div>
        <TraceChart samples={trace.current} />
      </aside>
    </div>
  );
}

function Readout({ label, value, unit, hint }: { label: string; value: number; unit: string; hint: string }) {
  return (
    <div className="readout" title={hint}>
      <span className="readout-label">{label}</span>
      <span className="readout-value">
        {value.toFixed(1)}
        <small>{unit}</small>
      </span>
    </div>
  );
}

function disposeObjectTree(root: THREE.Object3D): void {
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();
  const textures = new Set<THREE.Texture>();
  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (mesh.geometry) geometries.add(mesh.geometry);
    const mat = mesh.material as THREE.Material | THREE.Material[] | undefined;
    const collect = (m: THREE.Material) => {
      materials.add(m);
      const map = (m as THREE.MeshStandardMaterial).map;
      if (map) textures.add(map);
    };
    if (Array.isArray(mat)) mat.forEach(collect);
    else if (mat !== undefined) collect(mat);
  });
  textures.forEach((t) => disposeTexture(t));
  materials.forEach((m) => m.dispose());
  geometries.forEach((g) => g.dispose());
}

function computeModelFraming(group: THREE.Object3D): { radius: number; home: THREE.Vector3 } {
  const r = new THREE.Box3().setFromObject(group).getSize(new THREE.Vector3()).length() / 2;
  const radius = Math.max(r, 0.5);
  return {
    radius,
    home: new THREE.Vector3(1.9, 1.45, 2.5).normalize().multiplyScalar(radius * 2.25),
  };
}

interface SceneSlot {
  activeModel: AirframeModel | null;
  framing: { radius: number; home: THREE.Vector3 };
  readonly pivot: THREE.Group;
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
}

/** The 3D viewport. Owns one WebGL renderer and swaps airframe meshes inside
 *  its pivot so switching Demo airframes never churns WebGL contexts. */
function Scene({
  roll,
  pitch,
  yaw,
  airframe,
  motors,
  spinPreview,
  onModelChange,
}: {
  roll: number;
  pitch: number;
  yaw: number;
  airframe: number | null;
  motors: readonly number[];
  spinPreview: boolean;
  onModelChange: (info: AttitudeModelInfo) => void;
}) {
  const host = useRef<HTMLDivElement>(null);
  const slotRef = useRef<SceneSlot | null>(null);
  const target = useRef({ roll, pitch, yaw, motors, spinPreview });
  target.current = { roll, pitch, yaw, motors, spinPreview };
  const modelCallback = useRef(onModelChange);
  modelCallback.current = onModelChange;

  useEffect(() => {
    const element = host.current;
    if (element === null || NO_CANVAS) return;

    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    } catch {
      element.textContent = 'This browser cannot draw 3D (no WebGL). The instrument beside this still shows the attitude.';
      return;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    element.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    // A studio environment, so metal and clear-coated carbon have something to reflect.
    const pmrem = new THREE.PMREMGenerator(renderer);
    const environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environment = environment;
    const camera = new THREE.PerspectiveCamera(38, 1, 0.1, 100);
    camera.position.set(1.9, 1.45, 2.5);
    camera.lookAt(0, 0, 0);

    const hemi = new THREE.HemisphereLight(0xf2f6ff, 0x323a48, 0.75);
    scene.add(hemi);
    const key = new THREE.DirectionalLight(0xffffff, 2.1);
    key.position.set(3, 5, 2);
    scene.add(key);
    // Soft fill from front-left so dark carbon arms never crush to black.
    const fill = new THREE.DirectionalLight(0xd6e6ff, 0.7);
    fill.position.set(-3.5, 2.5, 3);
    scene.add(fill);
    // A rim light from behind, so dark carbon still has an edge.
    const rim = new THREE.DirectionalLight(0x8fc0ff, 1.8);
    rim.position.set(-3, 2, -4);
    scene.add(rim);

    const makeGrid = (palette: ViewportThemePalette) => {
      const next = new THREE.GridHelper(8, 16, palette.gridCenter, palette.gridMinor);
      next.position.y = -0.9;
      const mat = next.material as THREE.Material;
      mat.transparent = true;
      mat.opacity = palette.gridOpacity;
      return next;
    };

    const initialPalette = viewportThemePalette(document.documentElement.dataset.theme);
    let grid = makeGrid(initialPalette);
    scene.add(grid);

    const shadow = contactShadow(-0.895);
    const shadowMaterial = shadow.material as THREE.MeshBasicMaterial;
    scene.add(shadow);

    // A fixed north arrow on the ground, so heading reads against something.
    const northMaterial = new THREE.MeshBasicMaterial({ color: initialPalette.northColor });
    const north = new THREE.Mesh(
      new THREE.ConeGeometry(0.08, 0.3, 3),
      northMaterial,
    );
    north.rotation.x = -Math.PI / 2;
    north.position.set(0, -0.88, -3.2);
    scene.add(north);

    const applyScenePalette = (palette: ViewportThemePalette) => {
      scene.environmentIntensity = palette.environmentIntensity;
      hemi.color.setHex(palette.hemisphereSky);
      hemi.groundColor.setHex(palette.hemisphereGround);
      hemi.intensity = palette.hemisphereIntensity;
      key.color.setHex(palette.keyColor);
      key.intensity = palette.keyIntensity;
      fill.color.setHex(palette.fillColor);
      fill.intensity = palette.fillIntensity;
      rim.color.setHex(palette.rimColor);
      rim.intensity = palette.rimIntensity;
      northMaterial.color.setHex(palette.northColor);
      shadowMaterial.opacity = palette.shadowOpacity;

      scene.remove(grid);
      grid.geometry.dispose();
      const oldMat = grid.material as THREE.Material | THREE.Material[];
      if (Array.isArray(oldMat)) oldMat.forEach((m) => m.dispose());
      else oldMat.dispose();
      grid = makeGrid(palette);
      scene.add(grid);
    };
    applyScenePalette(initialPalette);

    const themeObserver = new MutationObserver(() => {
      applyScenePalette(viewportThemePalette(document.documentElement.dataset.theme));
    });
    themeObserver.observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['data-theme'],
    });

    const pivot = new THREE.Group();
    scene.add(pivot);

    // Drag to orbit, scroll or pinch to zoom, right-drag to pan; double-click
    // puts the camera back where it started.
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.12;
    controls.target.set(0, 0, 0);

    const slot: SceneSlot = {
      activeModel: null,
      framing: { radius: 1, home: new THREE.Vector3(1.9, 1.45, 2.5) },
      pivot,
      camera,
      controls,
    };
    slotRef.current = slot;

    const resetView = () => {
      camera.position.copy(slot.framing.home);
      controls.target.set(0, 0, 0);
      controls.update();
    };
    renderer.domElement.addEventListener('dblclick', resetView);

    const current = new THREE.Quaternion();
    const wanted = new THREE.Quaternion();
    const euler = new THREE.Euler(0, 0, 0, 'YXZ');
    let frame = 0;
    let last = performance.now();

    const resize = () => {
      const { clientWidth: w, clientHeight: h } = element;
      if (w === 0 || h === 0) return;
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    };
    const observer = new ResizeObserver(resize);
    observer.observe(element);
    resize();

    const reduceMotion = window.matchMedia?.('(prefers-reduced-motion: reduce)').matches ?? false;

    const tick = (now: number) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      const t = target.current;
      // Body to three.js: yaw clockwise from above is -Y, pitch nose up is +X,
      // roll right wing down is -Z.
      euler.set(t.pitch * DEG, -t.yaw * DEG, -t.roll * DEG, 'YXZ');
      wanted.setFromEuler(euler);
      current.slerp(wanted, reduceMotion ? 1 : 1 - Math.exp(-dt * 18));
      pivot.quaternion.copy(current);

      const activeModel = slot.activeModel;
      if (activeModel !== null) {
        activeModel.props.forEach((prop, i) => {
          const reported = motorLevel(t.motors[i] ?? 0);
          const level = t.spinPreview ? Math.max(reported, 0.35) : reported;
          if (level > 0 && !reduceMotion) prop.rotateY((activeModel.spins[i] ?? 1) * level * dt * 60);
          // The disc fills in as a prop speeds up, the way a spinning prop reads.
          const disc = prop.userData.disc as THREE.Mesh | undefined;
          if (disc !== undefined) (disc.material as THREE.MeshBasicMaterial).opacity = 0.05 + level * 0.18;
        });
      }

      controls.update();

      renderer.render(scene, camera);
      frame = requestAnimationFrame(tick);
    };
    frame = requestAnimationFrame(tick);

    return () => {
      slotRef.current = null;
      slot.activeModel = null;
      themeObserver.disconnect();
      cancelAnimationFrame(frame);
      renderer.domElement.removeEventListener('dblclick', resetView);
      controls.dispose();
      observer.disconnect();
      disposeObjectTree(scene);
      environment.dispose();
      pmrem.dispose();
      renderer.dispose();
      element.removeChild(renderer.domElement);
    };
  }, []);

  useEffect(() => {
    const slot = slotRef.current;
    if (slot === null) return;

    const mountModel = (nextModel: AirframeModel, source: 'cad' | 'fallback') => {
      if (slot.activeModel !== null) {
        slot.pivot.remove(slot.activeModel.group);
        disposeObjectTree(slot.activeModel.group);
      }
      slot.activeModel = nextModel;
      slot.pivot.add(nextModel.group);
      slot.framing = computeModelFraming(nextModel.group);
      slot.controls.minDistance = slot.framing.radius * 0.9;
      slot.controls.maxDistance = slot.framing.radius * 6;
      slot.controls.target.set(0, 0, 0);
      slot.camera.position.copy(slot.framing.home);
      slot.controls.update();
      modelCallback.current({ label: nextModel.label, source });
    };

    mountModel(buildAirframe(airframe), 'fallback');

    // Upgrade to the real CAD airframe mesh (AK Q5 Mk1, AK W2 Mk1, AK W1 Mk1)
    // once its binary .msh bundle loads; the procedural model renders immediately
    // until then and stays as the fallback if assets are unavailable.
    const abort = new AbortController();
    void loadCadAirframe(airframe, import.meta.env.BASE_URL, abort.signal).then((cadModel) => {
      if (cadModel === null) return;
      if (abort.signal.aborted || slotRef.current !== slot) {
        disposeObjectTree(cadModel.group);
        return;
      }
      mountModel(cadModel, 'cad');
    });

    return () => {
      abort.abort();
    };
  }, [airframe]);

  return (
    <>
      <div className="scene" ref={host} aria-label="3D view of the airframe at the board's reported attitude" role="img" />
      <div className="viewport-hint" aria-hidden="true">Drag to rotate · scroll to zoom · right-drag to pan · double-click to reset</div>
    </>
  );
}

/** A soft round shadow on the ground under the model; fixed, like a studio floor. */
function contactShadow(y: number): THREE.Mesh {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 128;
  const ctx = canvas.getContext('2d');
  if (ctx !== null) {
    const g = ctx.createRadialGradient(64, 64, 0, 64, 64, 64);
    g.addColorStop(0, 'rgba(0,0,0,0.55)');
    g.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, 128, 128);
  }
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(3, 3),
    new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(canvas), transparent: true, depthWrite: false }),
  );
  mesh.rotation.x = -Math.PI / 2;
  mesh.position.y = y;
  return mesh;
}

/** A primary-flight-display style horizon with a roll scale and a heading strip. */
function Horizon({ roll, pitch, heading }: { roll: number; pitch: number; heading: number }) {
  const size = 220;
  const r = size / 2;
  const pxPerDeg = 2.4;
  const ladder = [-30, -20, -10, 10, 20, 30];
  const ticks = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60];

  return (
    <figure className="horizon" aria-label={`Horizon: roll ${roll.toFixed(0)} degrees, pitch ${pitch.toFixed(0)} degrees, heading ${heading.toFixed(0)}`}>
      <svg viewBox={`0 0 ${size} ${size + 34}`} width="100%">
        <defs>
          <clipPath id="ak-horizon-clip">
            <circle cx={r} cy={r} r={r - 14} />
          </clipPath>
        </defs>
        <g clipPath="url(#ak-horizon-clip)">
          <g transform={`rotate(${-roll} ${r} ${r}) translate(0 ${pitch * pxPerDeg})`}>
            <rect x={-size} y={-size * 2 + r} width={size * 3} height={size * 2} fill="var(--sky)" />
            <rect x={-size} y={r} width={size * 3} height={size * 2} fill="var(--ground)" />
            <line x1={-size} x2={size * 2} y1={r} y2={r} stroke="var(--horizon-ink)" strokeWidth="1.5" />
            {ladder.map((d) => (
              <g key={d}>
                <line
                  x1={r - (Math.abs(d) % 20 === 0 ? 30 : 18)}
                  x2={r + (Math.abs(d) % 20 === 0 ? 30 : 18)}
                  y1={r - d * pxPerDeg}
                  y2={r - d * pxPerDeg}
                  stroke="var(--horizon-ink)"
                  strokeWidth="1"
                  opacity="0.85"
                />
                <text x={r + 36} y={r - d * pxPerDeg + 4} className="horizon-ladder-num">
                  {Math.abs(d)}
                </text>
              </g>
            ))}
          </g>
        </g>
        <circle cx={r} cy={r} r={r - 14} fill="none" stroke="var(--rule-strong)" strokeWidth="1.5" />
        {ticks.map((d) => {
          const a = (d - 90) * DEG;
          const inner = d % 30 === 0 ? r - 26 : r - 21;
          return (
            <line
              key={d}
              x1={r + Math.cos(a) * inner}
              y1={r + Math.sin(a) * inner}
              x2={r + Math.cos(a) * (r - 14)}
              y2={r + Math.sin(a) * (r - 14)}
              stroke="var(--horizon-ink)"
              strokeOpacity="0.9"
              strokeWidth={d === 0 ? 2.5 : 1.2}
            />
          );
        })}
        <g transform={`rotate(${-roll} ${r} ${r})`}>
          <path d={`M ${r} ${30} l -6 -10 h 12 z`} fill="var(--horizon-symbol)" stroke="rgba(0,0,0,0.45)" strokeWidth="0.8" />
        </g>
        {/* the fixed aircraft symbol */}
        <path d={`M ${r - 52} ${r} h 32 l 8 8 l 8 -8 h 32`} fill="none" stroke="rgba(0,0,0,0.45)" strokeWidth="5.5" strokeLinejoin="round" strokeLinecap="round" />
        <path d={`M ${r - 52} ${r} h 32 l 8 8 l 8 -8 h 32`} fill="none" stroke="var(--horizon-symbol)" strokeWidth="3.5" strokeLinejoin="round" strokeLinecap="round" />
        <circle cx={r} cy={r} r="2.5" fill="var(--horizon-symbol)" stroke="rgba(0,0,0,0.45)" strokeWidth="0.8" />

        <HeadingStrip y={size + 6} width={size} heading={heading} />
      </svg>
    </figure>
  );
}

function HeadingStrip({ y, width, heading }: { y: number; width: number; heading: number }) {
  const span = 90;
  const px = width / span;
  const marks: number[] = [];
  const first = Math.ceil((heading - span / 2) / 10) * 10;
  for (let d = first; d <= heading + span / 2; d += 10) marks.push(d);
  const label = (d: number) => {
    const w = wrap360(d);
    return ({ 0: 'N', 90: 'E', 180: 'S', 270: 'W' } as Record<number, string>)[w] ?? String(w / 10);
  };
  return (
    <g>
      <rect x="0" y={y} width={width} height="26" rx="3" fill="var(--sunken)" stroke="var(--rule)" />
      {marks.map((d) => {
        const x = width / 2 + (d - heading) * px;
        return (
          <g key={d}>
            <line x1={x} x2={x} y1={y} y2={y + (d % 30 === 0 ? 9 : 5)} stroke="var(--ink-soft)" />
            {d % 30 === 0 && (
              <text x={x} y={y + 21} textAnchor="middle" className="horizon-num">
                {label(d)}
              </text>
            )}
          </g>
        );
      })}
      <path d={`M ${width / 2} ${y} l -5 -6 h 10 z`} fill="var(--select)" />
    </g>
  );
}

/** Roll, pitch and heading over the last ten seconds. */
function TraceChart({ samples }: { samples: readonly Sample[] }) {
  const canvas = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const element = canvas.current;
    if (NO_CANVAS) return;
    const context = element?.getContext('2d');
    if (!element || !context) return;
    const ratio = Math.min(window.devicePixelRatio, 2);
    const w = element.clientWidth;
    const h = element.clientHeight;
    element.width = w * ratio;
    element.height = h * ratio;
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, w, h);

    const css = getComputedStyle(element);
    const color = (name: string) => css.getPropertyValue(name).trim() || '#888';
    context.strokeStyle = color('--rule');
    context.lineWidth = 1;
    for (const d of [-90, -45, 0, 45, 90]) {
      const y = h / 2 - (d / 180) * h;
      context.beginPath();
      context.moveTo(0, y);
      context.lineTo(w, y);
      context.stroke();
    }
    if (samples.length < 2) return;
    const end = samples[samples.length - 1]!.t;
    const series: Array<[keyof Sample, string]> = [
      ['roll', color('--select')],
      ['pitch', color('--target')],
      ['yaw', color('--caution')],
    ];
    for (const [key, stroke] of series) {
      context.strokeStyle = stroke;
      context.lineWidth = 1.6;
      context.beginPath();
      samples.forEach((s, i) => {
        const x = w - ((end - s.t) / TRACE_SECONDS) * w;
        const y = h / 2 - ((s[key] as number) / 180) * h;
        if (i === 0) context.moveTo(x, y);
        else context.lineTo(x, y);
      });
      context.stroke();
    }
  });

  return (
    <figure className="att-trace">
      <figcaption>
        <span className="key select">roll</span>
        <span className="key target">pitch</span>
        <span className="key caution">heading</span>
        <span className="muted">last {TRACE_SECONDS} s, ±90°</span>
      </figcaption>
      <canvas ref={canvas} aria-label="Roll, pitch and heading over the last ten seconds" />
    </figure>
  );
}

function wrap360(deg: number): number {
  return ((deg % 360) + 360) % 360;
}

function wrap180(deg: number): number {
  const w = wrap360(deg);
  return w > 180 ? w - 360 : w;
}
