import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import * as M from './orient_math.js';

// ---- state -------------------------------------------------------------------------

const $ = (selector) => document.querySelector(selector);
const filter = new M.PhysicalFilter({ kp: 3.0, ki: 0.02 });

/** What the firmware's `accel` field holds. This firmware's drivers flip the
 *  chip's sign, so it is the gravity direction (the contract's); a build that
 *  did not would hold the chip's specific force. The page needs to know, because
 *  it works the chip's own reading out from it. A simulated board says which it
 *  is; for a real one it is the selector's value, remembered between visits. */
function accelConvention() {
  if (latest?.accel_convention) return latest.accel_convention;
  return $('#accelConv').value;
}
try {
  const saved = localStorage.getItem('imu-orient.accelConv');
  if (saved) $('#accelConv').value = saved;
} catch { /* a private window has no storage; the default stands */ }
$('#accelConv').addEventListener('change', () => {
  try { localStorage.setItem('imu-orient.accelConv', $('#accelConv').value); } catch { /* fine */ }
  filter.q = null; // the filter was fed the other sign
  filter.integral = [0, 0, 0];
  headingOffsetDeg = 0;
});
let latest = null;
let lastMono = null;
let headingOffsetDeg = 0; // applied to the firmware's belief so headings line up
let solved = null; // result of solveMounting
const poses = { level: null, nose: null, right: null };
let capture = null; // { pose, frames: [] }

const fmt = (v, d = 3) => (Number.isFinite(v) ? v.toFixed(d) : '–');
const deg = (rad) => rad * M.R2D;

// ---- three.js scenes -------------------------------------------------------------------

function makeScene(container, cameraPos) {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  container.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x2f343c);
  const camera = new THREE.PerspectiveCamera(40, 1, 0.1, 200);
  camera.position.set(...cameraPos);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(0, 0, 0);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x252a31, 1.3));
  const key = new THREE.DirectionalLight(0xffffff, 1.5);
  key.position.set(4, 8, 5);
  scene.add(key);
  const rim = new THREE.DirectionalLight(0x8abbff, 0.8);
  rim.position.set(-4, 3, -6);
  scene.add(rim);

  const resize = () => {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(container);
  resize();
  return { scene, camera, renderer, controls };
}

function labelSprite(text, color = '#ffffff', size = 1.0) {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 128;
  const ctx = canvas.getContext('2d');
  ctx.font = 'bold 84px sans-serif';
  ctx.fillStyle = color;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 64, 70);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas), transparent: true, depthTest: false }));
  sprite.scale.set(size, size, 1);
  return sprite;
}

function surfaceTexture(lines, bg, fg) {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 384;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, 512, 384);
  ctx.strokeStyle = 'rgba(255,255,255,0.25)';
  ctx.lineWidth = 6;
  ctx.strokeRect(10, 10, 492, 364);
  ctx.fillStyle = fg;
  ctx.font = 'bold 54px sans-serif';
  ctx.textAlign = 'center';
  lines.forEach((line, i) => ctx.fillText(line, 256, 150 + i * 70));
  const texture = new THREE.CanvasTexture(canvas);
  texture.anisotropy = 4;
  return texture;
}

const MODELS = {
  lsm6dso: { name: 'LSM6DSO', sx: 2.54, sy: 1.78, color: '#2f46a8' },
  bno055: { name: 'BNO055', sx: 2.0, sy: 2.7, color: '#5a2d91' },
  generic: { name: 'IMU board', sx: 2.2, sy: 2.2, color: '#3a4a6a' },
};

/** The board, drawn in the SENSOR frame: x, y in the PCB plane and z out of the
 *  chip's face. `opts.rot` turns the PCB about z in 90° steps and `opts.chipBottom`
 *  flips it, so the drawing can be made to match how the real board is built. */
function makeBoard(spec, opts) {
  const group = new THREE.Group();
  const pcb = new THREE.Group();
  const t = 0.16;
  const side = new THREE.MeshStandardMaterial({ color: spec.color, roughness: 0.6 });
  const top = new THREE.MeshStandardMaterial({ map: surfaceTexture([spec.name, 'TOP'], spec.color, '#ffffff'), roughness: 0.55 });
  const bottom = new THREE.MeshStandardMaterial({ map: surfaceTexture(['BOTTOM'], '#46604a', '#d6e6d8'), roughness: 0.7 });
  const body = new THREE.Mesh(new THREE.BoxGeometry(spec.sx, spec.sy, t), [side, side, side, side, top, bottom]);
  pcb.add(body);

  const chip = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.55, 0.1), new THREE.MeshStandardMaterial({ color: 0x15171a, roughness: 0.4 }));
  chip.position.set(0.1, 0.1, t / 2 + 0.05);
  const dot = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.02, 12), new THREE.MeshStandardMaterial({ color: 0xcccccc }));
  dot.rotation.x = Math.PI / 2;
  dot.position.set(-0.12, -0.08, t / 2 + 0.11);
  pcb.add(chip, dot);

  const white = new THREE.MeshStandardMaterial({ color: 0xe8e8e8, roughness: 0.5 });
  for (const dx of [-0.35, 0.35]) {
    const connector = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.35, 0.22), white);
    connector.position.set(dx, -spec.sy / 2 + 0.2, t / 2 + 0.11);
    pcb.add(connector);
  }
  const gold = new THREE.MeshStandardMaterial({ color: 0xd4a640, metalness: 0.6, roughness: 0.3 });
  const pads = Math.floor(spec.sx / 0.254) - 1;
  for (let i = 0; i < pads; i++) {
    const pad = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.04), gold);
    pad.position.set(-spec.sx / 2 + 0.25 + i * 0.254, spec.sy / 2 - 0.15, t / 2 + 0.02);
    pcb.add(pad);
  }

  pcb.rotation.z = (opts.rot * Math.PI) / 2;
  if (opts.chipBottom) pcb.rotation.x = Math.PI;
  group.add(pcb);

  // The chip's own axes, which are the ones every number on the page is about.
  const axes = [
    ['X', [1, 0, 0], 0xe76a6e],
    ['Y', [0, 1, 0], 0x32a467],
    ['Z', [0, 0, 1], 0x4c90f0],
  ];
  for (const [name, dir, color] of axes) {
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(...dir), new THREE.Vector3(0, 0, 0), 2.1, color, 0.35, 0.2);
    group.add(arrow);
    const label = labelSprite(name, '#' + color.toString(16).padStart(6, '0'), 0.7);
    label.position.set(dir[0] * 2.6, dir[1] * 2.6, dir[2] * 2.6);
    group.add(label);
  }
  return group;
}

function makeGhost(spec, opts) {
  const group = new THREE.Group();
  const geometry = new THREE.EdgesGeometry(new THREE.BoxGeometry(spec.sx, spec.sy, 0.3));
  const lines = new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: 0xec9a3c }));
  const outer = new THREE.Group();
  outer.add(lines);
  const chip = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.BoxGeometry(0.55, 0.55, 0.1)),
    new THREE.LineBasicMaterial({ color: 0xec9a3c }),
  );
  chip.position.set(0.1, 0.1, 0.2);
  outer.add(chip);
  outer.rotation.z = (opts.rot * Math.PI) / 2;
  if (opts.chipBottom) outer.rotation.x = Math.PI;
  group.add(outer);
  return group;
}

function makeAircraft() {
  // Nose -z, right wing +x, up +y: the same axes as the configurator's mesh.
  const group = new THREE.Group();
  const shape = new THREE.Shape();
  shape.moveTo(0, -2.2);
  shape.lineTo(2.6, 1.0);
  shape.lineTo(2.6, 1.5);
  shape.lineTo(0, 0.7);
  shape.lineTo(-2.6, 1.5);
  shape.lineTo(-2.6, 1.0);
  shape.closePath();
  const geometry = new THREE.ExtrudeGeometry(shape, { depth: 0.18, bevelEnabled: false });
  geometry.rotateX(Math.PI / 2);
  const wing = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color: 0x8f99a8, roughness: 0.6 }));
  group.add(wing);
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.28, 0.8, 18), new THREE.MeshStandardMaterial({ color: 0xec9a3c }));
  nose.rotation.x = -Math.PI / 2;
  nose.position.set(0, 0.05, -2.5);
  group.add(nose);
  const right = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.25, 0.7), new THREE.MeshStandardMaterial({ color: 0x4c90f0 }));
  right.position.set(2.45, 0.05, 1.2);
  const left = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.25, 0.7), new THREE.MeshStandardMaterial({ color: 0xe76a6e }));
  left.position.set(-2.45, 0.05, 1.2);
  group.add(right, left);
  return group;
}

function groundFor(sceneBundle, size) {
  const grid = new THREE.GridHelper(size, size, 0x5f6b7c, 0x404854);
  grid.position.y = -3;
  sceneBundle.scene.add(grid);
  const north = labelSprite('N', '#bd6bbd', 1.4);
  north.position.set(0, -2.7, -size / 2 + 0.5);
  const east = labelSprite('E', '#abb3bf', 1.1);
  east.position.set(size / 2 - 0.5, -2.7, 0);
  sceneBundle.scene.add(north, east);
}

const A = makeScene($('#sceneA'), [0, 5.5, 9.5]);
const B = makeScene($('#sceneB'), [0, 4.5, 9]);
groundFor(A, 14);
groundFor(B, 14);

let boardGroup = null;
let ghostGroup = null;
let boardKey = '';
const aircraft = makeAircraft();
aircraft.matrixAutoUpdate = false; // the matrix is set directly each frame, and three.js would rebuild it from position/rotation
B.scene.add(aircraft);

function rebuildBoard(force = false) {
  const choice = $('#modelSelect').value;
  const driver = (latest?.imu?.driver || '').toLowerCase();
  const key = choice === 'auto' ? (driver.includes('bno') ? 'bno055' : driver.includes('lsm6') ? 'lsm6dso' : 'generic') : choice;
  const opts = { rot: Number($('#pcbRot').value), chipBottom: $('#chipBottom').checked };
  const signature = `${key}|${opts.rot}|${opts.chipBottom}`;
  if (!force && signature === boardKey) return;
  boardKey = signature;
  for (const g of [boardGroup, ghostGroup]) if (g) A.scene.remove(g);
  boardGroup = makeBoard(MODELS[key], opts);
  ghostGroup = makeGhost(MODELS[key], opts);
  for (const g of [boardGroup, ghostGroup]) {
    g.matrixAutoUpdate = false;
    A.scene.add(g);
  }
}
for (const id of ['#modelSelect', '#pcbRot', '#chipBottom']) $(id).addEventListener('change', () => rebuildBoard());
rebuildBoard(true);

function applyMatrix(object, R) {
  const m = new THREE.Matrix4();
  m.set(
    R[0][0], R[0][1], R[0][2], 0,
    R[1][0], R[1][1], R[1][2], 0,
    R[2][0], R[2][1], R[2][2], 0,
    0, 0, 0, 1,
  );
  object.matrix.copy(m);
  object.matrixWorldNeedsUpdate = true;
}

// ---- the stream ---------------------------------------------------------------------

const events = new EventSource('/events');
events.onmessage = (event) => onState(JSON.parse(event.data));
events.onerror = () => setConn('bad', 'page lost the server');

function setConn(kind, text) {
  const el = $('#conn');
  el.className = `chip ${kind}`;
  el.textContent = text;
}

/** The alignment the firmware is using, in degrees (floats if it told us). */
function currentAlign(state) {
  if (state.align) return state.align;
  if (state.imu) return state.imu.align_reported;
  return [0, 0, 0];
}

function onState(state) {
  latest = state;
  if (!state.connected) {
    setConn('warn', state.message || 'waiting for the board');
    $('#rates').textContent = '';
    return;
  }
  if (!state.imu_present || !state.imu) {
    setConn('bad', `${state.product}: no IMU reported`);
    return;
  }
  setConn('ok', `${state.product} · ${state.imu.driver}`);
  $('#rates').textContent = `${state.hz.toFixed(0)} readings/s · ${state.imu.samples} samples · ${state.imu.errors} errors`;
  rebuildBoard();

  const align = currentAlign(state);
  const aligned = { accel: state.imu.accel_g, gyro: state.imu.gyro_rad_s };
  const unaligned = M.sensorFromAligned(align, aligned.accel);
  const raw = {
    // What the chip itself measured: specific force, +1 g on the axis pointing up.
    accel: accelConvention() === 'gravity' ? M.neg(unaligned) : unaligned,
    gyro: M.sensorFromAligned(align, aligned.gyro),
  };
  const dt = lastMono === null ? 0 : Math.min(0.2, Math.max(0, state.mono - lastMono));
  lastMono = state.mono;
  if (dt > 0 || filter.q === null) filter.update(raw.gyro, raw.accel, dt || 0.025);

  const frame = { state, align, aligned, raw };
  latest.frame = frame;
  if (capture) feedCapture(frame);
}

// ---- drawing and numbers, once per animation frame ---------------------------------------

function render() {
  requestAnimationFrame(render);
  const frame = latest?.frame;
  if (frame && filter.q) {
    const R_ns = filter.matrix();
    const R_belief = beliefMatrix(frame);
    applyMatrix(boardGroup, M.sensorMeshMatrix(R_ns));
    applyMatrix(ghostGroup, M.sensorMeshMatrix(R_belief));
    const fw = frame.state.status;
    // Exactly what the configurator does with these three numbers.
    applyMatrix(aircraft, M.configuratorMeshMatrix(fw.roll, fw.pitch, fw.yaw));
    updateNumbers(frame, R_ns);
  }
  for (const s of [A, B]) {
    s.controls.update();
    s.renderer.render(s.scene, s.camera);
  }
}

function beliefMatrix(frame) {
  const fw = frame.state.status;
  const base = M.firmwareBeliefSensorToNed(fw, frame.align);
  return M.matMul(M.rotZ(headingOffsetDeg * M.D2R), base);
}

/** Roll, pitch, yaw of the BODY, from the filter, under a mounting P. */
function physicalAngles(R_ns, P) {
  return M.anglesFromBodyToNed(M.matMul(R_ns, M.transpose(P)));
}

$('#matchHeading').addEventListener('click', () => {
  const frame = latest?.frame;
  if (!frame || !filter.q) return;
  const P = solved?.P ?? M.alignMatrix(...frame.align);
  const phys = physicalAngles(filter.matrix(), P).yaw;
  const fw = frame.state.status.yaw;
  headingOffsetDeg = M.angleDiffDeg(phys, fw);
});
$('#resetFilter').addEventListener('click', () => {
  filter.q = null;
  filter.integral = [0, 0, 0];
  headingOffsetDeg = 0;
});

// ---- live numbers -----------------------------------------------------------------------------

function row(label, v, note = '', cls = '') {
  const cells = v.map((x) => `<td class="${cls}">${fmt(x)}</td>`).join('');
  return `<tr><td>${label}</td>${cells}<td>${note}</td></tr>`;
}

function updateNumbers(frame, R_ns) {
  const P = solved?.P ?? null;
  const rows = [];
  rows.push(row('Chip accel, raw (specific force, g)', frame.raw.accel, `|a| = ${fmt(M.norm(frame.raw.accel))} g; +1 on the axis that points up`));
  rows.push(row('Firmware accel (after its alignment)', frame.aligned.accel, 'what the estimator reads as the gravity direction: z = +1 when level'));
  if (P) {
    const expect = M.expectedFirmwareAccel(P, frame.raw.accel);
    const off = M.norm(M.sub(expect, frame.aligned.accel)) > 0.15;
    rows.push(row('…what the contract wants for your mounting', expect, off ? 'MISMATCH with the line above' : 'matches', off ? 'off' : 'ok'));
  }
  rows.push(row('Chip gyro, raw (°/s)', frame.raw.gyro.map(deg), ''));
  rows.push(row('Firmware gyro (after its alignment, °/s)', frame.aligned.gyro.map(deg), ''));
  if (P) {
    const expect = M.expectedFirmwareGyro(P, frame.raw.gyro).map(deg);
    const off = M.norm(M.sub(expect, frame.aligned.gyro.map(deg))) > 12 && M.norm(expect) > 15;
    rows.push(row('…what the body rates should be for your mounting', expect, off ? 'MISMATCH while moving' : '', off ? 'off' : ''));
  }
  $('#numbers tbody').innerHTML = rows.join('');

  const fw = frame.state.status;
  const Pcur = P ?? M.alignMatrix(...frame.align);
  const phys = physicalAngles(R_ns, Pcur);
  const cards = [];
  const sign = (name, fwv, ph) => {
    const d = M.angleDiffDeg(fwv, ph);
    const mirrored = Math.abs(ph) > 8 && Math.abs(M.angleDiffDeg(fwv, -ph)) < Math.abs(d) * 0.5;
    const bad = Math.abs(d) > 6;
    const note = bad ? (mirrored ? 'mirrored: opposite sign' : `differs by ${fmt(d, 1)}°`) : 'agrees';
    cards.push(`<div class="card ${bad ? 'bad' : 'good'}"><div class="k">${name}</div>
      <div class="v">${fmt(fwv, 1)}°</div>
      <div class="s">firmware · expected ${fmt(ph, 1)}° · ${note}</div></div>`);
  };
  sign('Roll (right wing down +)', fw.roll, phys.roll);
  sign('Pitch (nose up +)', fw.pitch, phys.pitch);
  const yawDiff = M.angleDiffDeg(fw.yaw, phys.yaw - 0);
  cards.push(`<div class="card"><div class="k">Yaw (nose right +)</div><div class="v">${fmt(fw.yaw, 1)}°</div>
    <div class="s">firmware · gyro-only here ${fmt(phys.yaw, 1)}° (drifts; use "Match headings")</div></div>`);
  const src = solved ? 'expected values use the mounting from your poses' : 'expected values assume the firmware\'s current alignment is right until you capture poses';
  $('#attitude').innerHTML = cards.join('') + `<div class="muted" style="grid-column:1/-1">${src}.</div>`;
}

// ---- capturing still poses ------------------------------------------------------------------

const STILL_GYRO = 0.12; // rad/s
const HOLD_S = 1.6;

function startCapture(pose) {
  capture = { pose, frames: [] };
  for (const button of document.querySelectorAll('[data-capture]')) button.disabled = true;
  const button = document.querySelector(`[data-capture="${pose}"]`);
  button.classList.add('busy');
  setState(pose, 'hold the board still…');
}

function setState(pose, text, ok = false) {
  const el = document.querySelector(`[data-state="${pose}"]`);
  el.textContent = text;
  el.className = `state${ok ? ' ok' : ''}`;
}

function feedCapture({ state, aligned, raw, align }) {
  const g = M.norm(raw.gyro);
  const a = M.norm(raw.accel);
  const still = g < STILL_GYRO && a > 0.9 && a < 1.1;
  const entry = { t: state.mono, fRaw: raw.accel, aAligned: aligned.accel, fw: state.status, align };
  if (!still) {
    capture.frames.length = 0;
    setState(capture.pose, 'moving… hold the board still');
    return;
  }
  capture.frames.push(entry);
  const span = capture.frames[capture.frames.length - 1].t - capture.frames[0].t;
  // The firmware's own estimate has to have stopped moving too, or the reading
  // is a snapshot of it settling rather than of where it settled.
  const settled = capture.frames.filter((f) => f.t > state.mono - 0.6);
  const spread = (key) => {
    const v = settled.map((f) => f.fw[key]);
    return Math.max(...v) - Math.min(...v);
  };
  if (settled.length > 3 && (spread('roll') > 0.4 || spread('pitch') > 0.4)) {
    capture.frames = settled.slice();
    setState(capture.pose, 'waiting for the firmware\'s estimate to settle…');
    return;
  }
  setState(capture.pose, `holding… ${Math.min(HOLD_S, span).toFixed(1)} / ${HOLD_S} s`);
  if (span >= HOLD_S) finishCapture();
}

function mean(vectors) {
  const n = vectors.length;
  return vectors[0].map((_, i) => vectors.reduce((s, v) => s + v[i], 0) / n);
}

function finishCapture() {
  const frames = capture.frames;
  const pose = capture.pose;
  poses[pose] = {
    f: mean(frames.map((f) => f.fRaw)),
    aAligned: mean(frames.map((f) => f.aAligned)),
    fw: {
      roll: mean(frames.map((f) => [f.fw.roll]))[0],
      pitch: mean(frames.map((f) => [f.fw.pitch]))[0],
    },
    align: frames[frames.length - 1].align,
  };
  capture = null;
  document.querySelector(`[data-capture="${pose}"]`).classList.remove('busy');
  document.querySelector(`[data-capture="${pose}"]`).classList.add('done');
  for (const button of document.querySelectorAll('[data-capture]')) button.disabled = false;
  setState(pose, `captured: chip accel ${poses[pose].f.map((v) => fmt(v, 2)).join(', ')} g`, true);
  analyse();
}

for (const button of document.querySelectorAll('[data-capture]')) {
  button.addEventListener('click', () => startCapture(button.dataset.capture));
}
$('#clearPoses').addEventListener('click', () => {
  for (const key of Object.keys(poses)) poses[key] = null;
  solved = null;
  capture = null;
  for (const button of document.querySelectorAll('[data-capture]')) {
    button.disabled = false;
    button.className = '';
  }
  for (const el of document.querySelectorAll('.state')) {
    el.textContent = '';
  }
  $('#verdict').innerHTML = '';
});

// ---- what the poses say -----------------------------------------------------------------------

/** The firmware's accel-only roll and pitch, from an `accel` vector it reads as
 *  the down direction (ak_estimator.c est_euler_from_q / est_gravity_correct). */
const fwAnglesFromAccel = (a) => ({
  roll: Math.atan2(a[1], a[2]) * M.R2D,
  pitch: Math.atan2(-a[0], Math.hypot(a[1], a[2])) * M.R2D,
});

function note(kind, title, body) {
  return `<div class="note ${kind}"><h3>${title}</h3>${body}</div>`;
}

function analyse() {
  const out = [];
  if (!poses.level || !poses.nose) {
    $('#verdict').innerHTML = note('info', 'Next', '<p>Capture the level pose and the nose-up pose; the right-side pose is a cross-check.</p>');
    return;
  }
  solved = M.solveMounting({ level: poses.level.f, nose: poses.nose.f, right: poses.right?.f ?? null });
  if (solved.error) {
    const why = solved.error;
    solved = null;
    $('#verdict').innerHTML = note('bad', 'Try that pose again', `<p>${why}</p>`);
    return;
  }
  const P = solved.P;
  const need = solved.angles;
  const cur = poses.level.align;
  const alignOk = M.norm(M.sub(
    M.matVec(M.alignMatrix(...cur), [1, 2, 3]),
    M.matVec(P, [1, 2, 3]),
  )) < 0.2;

  // 1. The mounting the poses reveal.
  const axisName = (v) => {
    const names = ['x', 'y', 'z'];
    const i = v.reduce((best, x, k, arr) => (Math.abs(x) > Math.abs(arr[best]) ? k : best), 0);
    return `${v[i] > 0 ? '+' : '−'}${names[i]}`;
  };
  const body = ['forward', 'right', 'down'];
  const lines = P.map((rowv, i) => `<li>body <b>${body[i]}</b> is the chip's <b>${axisName(rowv)}</b> axis</li>`).join('');
  out.push(note('info', 'What your poses say about the mounting', `
    <p>Nose-up pose tilted <b>${fmt(solved.noseTiltDeg, 1)}°</b>${solved.rightTiltDeg !== null ? `, right-side pose <b>${fmt(solved.rightTiltDeg, 1)}°</b>` : ''}.</p>
    <ul>${lines}</ul>
    ${solved.rightAgrees === false ? '<p><b>The right-side pose disagrees</b> with the nose pose: one of "nose" or "right" was the other way round. Start over.</p>' : ''}`));

  // 2. The alignment settings.
  const cmds = `set align_roll_deg ${fmt(need.roll, 1)}\nset align_pitch_deg ${fmt(need.pitch, 1)}\nset align_yaw_deg ${fmt(need.yaw, 1)}`;
  out.push(note(alignOk ? 'good' : 'bad', alignOk ? 'The firmware\'s alignment matches the mounting (for the gyro)' : 'The firmware\'s alignment does not match the mounting',
    `<p>Current: roll ${fmt(cur[0], 1)}°, pitch ${fmt(cur[1], 1)}°, yaw ${fmt(cur[2], 1)}°.
     Needed to turn this chip's axes into forward/right/down: roll <b>${fmt(need.roll, 1)}°</b>, pitch <b>${fmt(need.pitch, 1)}°</b>, yaw <b>${fmt(need.yaw, 1)}°</b>.</p>
     ${alignOk ? '' : `<p>To paste into the console (not sent from this page):</p><pre><code>${cmds}\nsave</code></pre>`}`));

  // 3. What the firmware does with the accelerometer.
  const checks = [];
  for (const [name, p] of Object.entries(poses)) {
    if (!p) continue;
    const asIs = fwAnglesFromAccel(p.aAligned);
    const negated = fwAnglesFromAccel(M.neg(p.aAligned));
    const err = (pred) => Math.abs(M.angleDiffDeg(pred.roll, p.fw.roll)) + Math.abs(M.angleDiffDeg(pred.pitch, p.fw.pitch));
    const down = M.neg(M.matVec(P, p.f)); // the contract's gravity direction in the body
    const truth = fwAnglesFromAccel(down);
    checks.push({ name, p, asIsErr: err(asIs), negErr: err(negated), truth });
  }
  const asIsErr = Math.max(...checks.map((c) => c.asIsErr));
  const negErr = Math.max(...checks.map((c) => c.negErr));
  const readsAsIs = asIsErr < 4;
  const table = `<table><thead><tr><th>pose</th><th>truth (contract)</th><th>firmware reports</th><th></th></tr></thead><tbody>${
    checks.map((c) => {
      const dr = M.angleDiffDeg(c.p.fw.roll, c.truth.roll);
      const dp = M.angleDiffDeg(c.p.fw.pitch, c.truth.pitch);
      const bad = Math.abs(dr) > 6 || Math.abs(dp) > 6;
      return `<tr><td>${c.name}</td><td>roll ${fmt(c.truth.roll, 1)}°, pitch ${fmt(c.truth.pitch, 1)}°</td>
        <td>roll ${fmt(c.p.fw.roll, 1)}°, pitch ${fmt(c.p.fw.pitch, 1)}°</td>
        <td class="${bad ? 'off' : 'ok'}">${bad ? 'wrong' : 'right'}</td></tr>`;
    }).join('')}</tbody></table>`;
  const allRight = checks.every((c) => Math.abs(M.angleDiffDeg(c.p.fw.roll, c.truth.roll)) <= 6 && Math.abs(M.angleDiffDeg(c.p.fw.pitch, c.truth.pitch)) <= 6);
  out.push(note(allRight ? 'good' : 'bad', allRight ? 'The firmware\'s attitude agrees with what you did' : 'The firmware\'s attitude does not match what you did', table));

  const gravityFw = accelConvention() === 'gravity';
  if (!gravityFw && readsAsIs && negErr > asIsErr + 8) {
    const withP = fwAnglesFromAccel(M.matVec(P, poses.level.f));
    out.push(note('bad', 'The accelerometer is read with the wrong sign', `
      <p>This firmware's attitude matches its own formulas applied to the accelerometer <b>exactly as the chip reports it</b>
      (worst pose off by ${fmt(asIsErr, 1)}°; with the sign flipped it would be off by ${fmt(negErr, 1)}°).
      Those formulas expect the <b>gravity direction</b> (z = +1 when level), the <b>negative</b> of what a chip measures,
      and nothing in this firmware flips it. No alignment can fix that: the alignment right for the gyro
      (${fmt(need.roll, 0)}°, ${fmt(need.pitch, 0)}°, ${fmt(need.yaw, 0)}°) would read this level board as
      <b>roll ${fmt(withP.roll, 0)}°</b>, upside down. This firmware's drivers flip it.</p>`));
  } else if (allRight) {
    out.push(note('good', 'Nothing to fix for this mounting', '<p>Move the board around: the solid and outlined boards should stay on top of each other.</p>'));
  } else if (gravityFw && !alignOk) {
    out.push(note('info', 'These readings follow from the alignment', `
      <p>The accelerometer sign is right on this firmware, so the disagreement above is the alignment: with
      roll ${fmt(cur[0], 1)}°, pitch ${fmt(cur[1], 1)}°, yaw ${fmt(cur[2], 1)}° the firmware turns this chip's axes into the wrong
      forward, right and down. Set the values above and capture the poses again.</p>`));
  } else if (gravityFw) {
    out.push(note('bad', 'The alignment matches, yet the attitude does not', `
      <p>That is not explained by the alignment or by the accelerometer's sign. Hold the board still and capture again;
      if it persists, the numbers in the table above are the evidence to look at.</p>`));
  }

  // 4. The configurator.
  const fw = latest?.frame?.state.status;
  if (fw) {
    const a = M.configuratorMeshMatrix(fw.roll, fw.pitch, fw.yaw);
    const b = M.contractMeshMatrix(fw.roll, fw.pitch, fw.yaw);
    let diff = 0;
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) diff = Math.max(diff, Math.abs(a[i][j] - b[i][j]));
    out.push(note(diff < 1e-6 ? 'good' : 'bad', 'The configurator\'s drawing',
      `<p>For the firmware's current angles, the configurator's formula and the contract's (pitch up +, roll right-wing-down +, yaw clockwise +)
       give the same picture (largest difference ${diff.toExponential(1)}). If the configurator looks backwards, the numbers it was given were.</p>`));
  }
  $('#verdict').innerHTML = out.join('');
}

render();
