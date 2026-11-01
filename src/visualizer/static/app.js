// Web visualizer for the NEO Gesture AI simulator (three.js, MIT).
//
// Simulator world: +X right, +Y forward, +Z up (as in simulator/cinematography.py).
// yaw = 0 -> the camera looks along +Y; a positive gimbal pitch is a downward tilt.
// All numbers come from the server (visualizer/server.py) over WebSocket; this file only renders.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const COLORS = {
  bg: 0x0b0f14,
  ground: 0x0f161e,
  grid: 0x1c2733,
  gridMajor: 0x2b3a4a,
  bounds: 0x3a4a5c,
  trail: 0x4cc9f0,
  plan: 0xe9ecef,
  thirds: 0x4cc9f0,
  golden: 0xf4c95d,
  frame: 0xffffff,
  target: 0xff7a59,
  human: 0xf2a65a,
  humanDark: 0xc97b3a,
  drone: 0xe8f1f2,
  droneDark: 0x2b3440,
  rotor: 0x4cc9f0,
  frustum: 0x7fb3d5,
  sight: 0x5c6f82,
};

const MOVEMENT_LABELS = { push_in: 'Push-in', pull_out: 'Pull-out', sweep: 'Sweep' };
const TRAIL_MAX = 20000;

const $ = (id) => document.getElementById(id);
const deg = (rad) => (rad * 180) / Math.PI;
const fmt = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d) : '—');
const fmtVec = (v, d = 2) => (Array.isArray(v) ? `[${v.map((x) => fmt(x, d)).join(', ')}]` : '—');

const app = {
  config: null,
  state: null,
  connected: false,
  ws: null,
  reconnectDelay: 500,
  epoch: null,
  planVersion: -1,
  planName: null,
  messages: 0,
  states: 0,
  lastStateAt: 0,
  log: [],
};
// For debugging and e2e checks: window.__viz.stats()
window.__viz = app;

// ---------------------------------------------------------------- renderer, cameras
const canvas = $('scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setClearColor(COLORS.bg, 1);
renderer.autoClear = false;

const scene = new THREE.Scene();

const mainCamera = new THREE.PerspectiveCamera(50, 1, 0.05, 500);
mainCamera.position.set(7.5, -6.5, 5.0); // side-top view: the drone on the left, the person on the right
const controls = new OrbitControls(mainCamera, canvas);
controls.target.set(1.5, 1.5, 1.0);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.495;
controls.update();

// Drone camera: fov is vertical, as in CompositionAnalyzer._camera_to_image.
const povCamera = new THREE.PerspectiveCamera(70, 16 / 9, 0.05, 200);
scene.add(povCamera);
// A short "double" only for drawing the field-of-view pyramid in the main view.
const frustumCamera = new THREE.PerspectiveCamera(70, 16 / 9, 0.05, 2.0);
const frustumHelper = new THREE.CameraHelper(frustumCamera);
if (typeof frustumHelper.setColors === 'function') {
  const c = (hex) => new THREE.Color(hex);
  frustumHelper.setColors(c(COLORS.frustum), c(COLORS.frustum), c(COLORS.frustum), c(COLORS.frustum), c(COLORS.bounds));
}
scene.add(frustumHelper);

scene.add(new THREE.HemisphereLight(0xcfe8ff, 0x1a222c, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 1.3);
sun.position.set(5, -4, 10);
scene.add(sun);

// ---------------------------------------------------------------- ground, grid, bounds
const groundGroup = new THREE.Group();
scene.add(groundGroup);

function makeGrid(min, max, step, color, opacity) {
  const pts = [];
  const eps = 1e-6;
  for (let x = Math.ceil(min[0] / step) * step; x <= max[0] + eps; x += step) pts.push(x, min[1], 0, x, max[1], 0);
  for (let y = Math.ceil(min[1] / step) * step; y <= max[1] + eps; y += step) pts.push(min[0], y, 0, max[0], y, 0);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
  return new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity }));
}

function buildGround(bounds) {
  groundGroup.clear();
  const min = bounds ? bounds.min : [-10, -10, 0];
  const max = bounds ? bounds.max : [10, 10, 5];
  const sx = max[0] - min[0];
  const sy = max[1] - min[1];
  const sz = max[2] - min[2];
  const plane = new THREE.Mesh(
    new THREE.PlaneGeometry(sx * 1.6, sy * 1.6),
    new THREE.MeshStandardMaterial({ color: COLORS.ground, roughness: 1 }),
  );
  plane.position.set((min[0] + max[0]) / 2, (min[1] + max[1]) / 2, -0.002);
  groundGroup.add(plane);
  groundGroup.add(makeGrid(min, max, 1, COLORS.grid, 0.9));
  groundGroup.add(makeGrid(min, max, 5, COLORS.gridMajor, 1));
  const box = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.BoxGeometry(sx, sy, sz)),
    new THREE.LineBasicMaterial({ color: COLORS.bounds, transparent: true, opacity: 0.6 }),
  );
  box.position.set((min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2);
  groundGroup.add(box);
  const axes = new THREE.AxesHelper(1);
  axes.position.set(0, 0, 0.003);
  groundGroup.add(axes);
}
buildGround(null);

// ---------------------------------------------------------------- drone
function buildDrone() {
  const g = new THREE.Group();
  const bodyMat = new THREE.MeshStandardMaterial({ color: COLORS.drone, roughness: 0.55, metalness: 0.1 });
  const darkMat = new THREE.MeshStandardMaterial({ color: COLORS.droneDark, roughness: 0.8 });
  // Body: the long side along +Y (the nose).
  g.add(new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.26, 0.06), bodyMat));
  // X-configuration arms: cylinder axis Y, rotation by +-45 degrees about Z -> diagonals in XY.
  const armGeo = new THREE.CylinderGeometry(0.012, 0.012, 0.44, 8);
  for (const sign of [1, -1]) {
    const arm = new THREE.Mesh(armGeo, darkMat);
    arm.rotation.z = (sign * Math.PI) / 4;
    g.add(arm);
  }
  const rotorGeo = new THREE.CircleGeometry(0.1, 24);
  const rotorMat = new THREE.MeshBasicMaterial({ color: COLORS.rotor, transparent: true, opacity: 0.35, side: THREE.DoubleSide });
  for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const rotor = new THREE.Mesh(rotorGeo, rotorMat);
    rotor.position.set(sx * 0.155, sy * 0.155, 0.045);
    g.add(rotor);
  }
  // Camera lens on the nose.
  const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.05, 12), new THREE.MeshStandardMaterial({ color: 0x0a0a0a }));
  lens.position.set(0, 0.15, -0.01);
  g.add(lens);
  // Nose pointer (the cone points along +Y).
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.035, 0.1, 12), new THREE.MeshStandardMaterial({ color: COLORS.target }));
  nose.position.set(0, 0.23, 0);
  g.add(nose);
  return g;
}
const droneGroup = buildDrone();
scene.add(droneGroup);

// ---------------------------------------------------------------- person and target
const humanGroup = new THREE.Group();
scene.add(humanGroup);

function buildHuman(height) {
  humanGroup.clear();
  const s = (height || 1.75) / 1.75;
  const skin = new THREE.MeshStandardMaterial({ color: COLORS.human, roughness: 0.85 });
  const cloth = new THREE.MeshStandardMaterial({ color: COLORS.humanDark, roughness: 0.9 });
  const leg = new THREE.CylinderGeometry(0.07 * s, 0.07 * s, 0.82 * s, 10);
  for (const x of [-0.1, 0.1]) {
    const m = new THREE.Mesh(leg, cloth);
    m.rotation.x = Math.PI / 2; // cylinder axis -> Z
    m.position.set(x * s, 0, 0.41 * s);
    humanGroup.add(m);
  }
  const torso = new THREE.Mesh(new THREE.BoxGeometry(0.36 * s, 0.2 * s, 0.6 * s), skin);
  torso.position.set(0, 0, 1.12 * s);
  humanGroup.add(torso);
  const arm = new THREE.CylinderGeometry(0.05 * s, 0.05 * s, 0.6 * s, 10);
  for (const x of [-0.24, 0.24]) {
    const m = new THREE.Mesh(arm, skin);
    m.rotation.x = Math.PI / 2;
    m.position.set(x * s, 0, 1.1 * s);
    humanGroup.add(m);
  }
  const head = new THREE.Mesh(new THREE.SphereGeometry(0.11 * s, 20, 14), skin);
  head.position.set(0, 0, 1.63 * s);
  humanGroup.add(head);
  // "Face": the figure is turned to the drone with its +Y side.
  const face = new THREE.Mesh(new THREE.BoxGeometry(0.08 * s, 0.03 * s, 0.05 * s), cloth);
  face.position.set(0, 0.105 * s, 1.63 * s);
  humanGroup.add(face);
}
buildHuman(1.75);

const targetMarker = new THREE.Group();
scene.add(targetMarker);
{
  const sphere = new THREE.Mesh(
    new THREE.SphereGeometry(0.07, 16, 12),
    new THREE.MeshStandardMaterial({ color: COLORS.target, emissive: COLORS.target, emissiveIntensity: 0.6 }),
  );
  targetMarker.add(sphere);
}
const targetRing = new THREE.Mesh(
  new THREE.RingGeometry(0.36, 0.42, 48),
  new THREE.MeshBasicMaterial({ color: COLORS.target, transparent: true, opacity: 0.6, side: THREE.DoubleSide }),
);
targetRing.position.z = 0.004;
scene.add(targetRing);

// Line of sight drone -> target.
const sightGeo = new THREE.BufferGeometry();
sightGeo.setAttribute('position', new THREE.Float32BufferAttribute(new Float32Array(6), 3));
const sightLine = new THREE.Line(sightGeo, new THREE.LineBasicMaterial({ color: COLORS.sight, transparent: true, opacity: 0.6 }));
sightLine.frustumCulled = false;
scene.add(sightLine);

// ---------------------------------------------------------------- flown trajectory
const trailPositions = new Float32Array(TRAIL_MAX * 3);
const trailAttr = new THREE.BufferAttribute(trailPositions, 3);
trailAttr.setUsage(THREE.DynamicDrawUsage);
const trailGeo = new THREE.BufferGeometry();
trailGeo.setAttribute('position', trailAttr);
trailGeo.setDrawRange(0, 0);
const trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: COLORS.trail }));
trailLine.frustumCulled = false;
scene.add(trailLine);
let trailCount = 0;

function trailPush(p) {
  if (trailCount > 0) {
    const i = (trailCount - 1) * 3;
    const dx = trailPositions[i] - p[0];
    const dy = trailPositions[i + 1] - p[1];
    const dz = trailPositions[i + 2] - p[2];
    if (dx * dx + dy * dy + dz * dz < 1e-8) return; // the drone is standing still -- do not duplicate the point
  }
  if (trailCount >= TRAIL_MAX) {
    trailPositions.copyWithin(0, 3, TRAIL_MAX * 3);
    trailCount = TRAIL_MAX - 1;
  }
  trailPositions[trailCount * 3] = p[0];
  trailPositions[trailCount * 3 + 1] = p[1];
  trailPositions[trailCount * 3 + 2] = p[2];
  trailCount += 1;
  trailGeo.setDrawRange(0, trailCount);
  trailAttr.needsUpdate = true;
}

function trailReset(points) {
  trailCount = 0;
  trailGeo.setDrawRange(0, 0);
  for (const p of points || []) trailPush(p);
  trailAttr.needsUpdate = true;
}

// ---------------------------------------------------------------- movement plan
const planGeo = new THREE.BufferGeometry();
const planLine = new THREE.Line(
  planGeo,
  new THREE.LineDashedMaterial({ color: COLORS.plan, dashSize: 0.2, gapSize: 0.12, transparent: true, opacity: 0.8 }),
);
planLine.frustumCulled = false;
planLine.visible = false;
scene.add(planLine);
const planEnd = new THREE.Mesh(
  new THREE.SphereGeometry(0.05, 12, 8),
  new THREE.MeshBasicMaterial({ color: COLORS.plan, transparent: true, opacity: 0.8 }),
);
planEnd.visible = false;
scene.add(planEnd);

function setPlan(path) {
  if (!path || path.length < 2) {
    planLine.visible = false;
    planEnd.visible = false;
    return;
  }
  planGeo.setFromPoints(path.map((p) => new THREE.Vector3(p[0], p[1], p[2])));
  planGeo.computeBoundingSphere();
  planLine.computeLineDistances();
  planLine.visible = true;
  const last = path[path.length - 1];
  planEnd.position.set(last[0], last[1], last[2]);
  planEnd.visible = true;
}

// ---------------------------------------------------------------- frame rectangle in 3D (a child object of the drone camera)
const frameGroup = new THREE.Group();
povCamera.add(frameGroup);

function buildFrame(grid, fovDeg, aspect) {
  frameGroup.clear();
  const hh = Math.tan(THREE.MathUtils.degToRad(fovDeg) / 2); // half the frame height at distance 1
  const hw = hh * aspect;
  const addLines = (segments, color, opacity) => {
    const pts = [];
    for (const [u1, v1, u2, v2] of segments) pts.push(u1 * hw, -v1 * hh, -1, u2 * hw, -v2 * hh, -1);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    const line = new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    line.frustumCulled = false;
    frameGroup.add(line);
  };
  addLines([[-1, -1, 1, -1], [1, -1, 1, 1], [1, 1, -1, 1], [-1, 1, -1, -1]], COLORS.frame, 0.55);
  const vlines = (xs) => xs.map((u) => [u, -1, u, 1]);
  const hlines = (ys) => ys.map((v) => [-1, v, 1, v]);
  addLines([...vlines(grid.thirds_x), ...hlines(grid.thirds_y)], COLORS.thirds, 0.75);
  addLines([...vlines(grid.golden_x), ...hlines(grid.golden_y)], COLORS.golden, 0.75);
}

// ---------------------------------------------------------------- composition grid over the camera view (SVG)
const gridSvg = $('grid');
const povMarker = $('pov-marker');

function buildSvgGrid(grid) {
  const ns = 'http://www.w3.org/2000/svg';
  gridSvg.replaceChildren();
  const add = (x1, y1, x2, y2, cls) => {
    const el = document.createElementNS(ns, 'line');
    el.setAttribute('x1', x1); el.setAttribute('y1', y1);
    el.setAttribute('x2', x2); el.setAttribute('y2', y2);
    el.setAttribute('class', cls);
    gridSvg.appendChild(el);
  };
  add(0, -0.06, 0, 0.06, 'center');
  add(-0.06, 0, 0.06, 0, 'center');
  for (const u of grid.golden_x) add(u, -1, u, 1, 'golden');
  for (const v of grid.golden_y) add(-1, v, 1, v, 'golden');
  for (const u of grid.thirds_x) add(u, -1, u, 1, 'thirds');
  for (const v of grid.thirds_y) add(-1, v, 1, v, 'thirds');
}

// ---------------------------------------------------------------- HUD
const ui = {
  conn: $('conn'),
  time: $('st-time'), pos: $('st-pos'), vel: $('st-vel'), att: $('st-att'), target: $('st-target'),
  dist: $('st-dist'), move: $('st-move'), progress: $('st-progress'), flags: $('st-flags'),
  thirds: $('sc-thirds'), thirdsV: $('sc-thirds-v'), golden: $('sc-golden'), goldenV: $('sc-golden-v'),
  framing: $('framing'), inframe: $('st-inframe'), pause: $('btn-pause'), log: $('log'), povLabel: $('pov-label'),
  tx: $('t-x'), ty: $('t-y'), tz: $('t-z'),
};

function log(line) {
  const t = new Date();
  const hh = String(t.getHours()).padStart(2, '0');
  const mm = String(t.getMinutes()).padStart(2, '0');
  const ss = String(t.getSeconds()).padStart(2, '0');
  app.log.push(`${hh}:${mm}:${ss} ${line}`);
  if (app.log.length > 6) app.log.shift();
  ui.log.textContent = app.log.join('\n');
}

function setConn(on, text) {
  app.connected = on;
  ui.conn.textContent = text;
  ui.conn.className = `conn ${on ? 'conn--on' : 'conn--off'}`;
}

let hudLast = 0;
function updateHud(st, now) {
  if (now - hudLast < 66) return; // ~15 Hz is enough for text
  hudLast = now;
  ui.time.textContent = `${fmt(st.t, 2)} s`;
  ui.pos.textContent = fmtVec(st.drone.pos, 2);
  ui.vel.textContent = `${fmtVec(st.drone.vel, 2)} · |v|=${fmt(Math.hypot(...st.drone.vel), 2)}`;
  ui.att.textContent = `yaw ${fmt(deg(st.camera.yaw), 1)}° · pitch ${fmt(deg(st.camera.pitch), 1)}°`;
  ui.target.textContent = fmtVec(st.target.pos, 2);
  ui.dist.textContent = `${fmt(st.target.distance, 2)} m`;
  if (st.movement) {
    ui.move.textContent = `${MOVEMENT_LABELS[st.movement.name] || st.movement.name} · ${fmt(st.movement.elapsed, 1)}/${fmt(st.movement.duration, 1)} s`;
    ui.progress.style.width = `${Math.round(st.movement.progress * 100)}%`;
  } else {
    ui.move.textContent = st.sim.demo ? 'demo: waiting for the next one' : 'none (hovering)';
    ui.progress.style.width = '0%';
  }
  const flags = [];
  if (st.sim.paused) flags.push('PAUSED');
  if (st.sim.demo) flags.push('main.py DEMO');
  if (st.drone.crashed) flags.push('CRASH');
  ui.flags.textContent = flags.join(' · ');
  ui.pause.textContent = st.sim.paused ? 'Resume' : 'Pause';

  ui.thirds.style.width = `${Math.round(st.composition.thirds * 100)}%`;
  ui.thirdsV.textContent = fmt(st.composition.thirds, 3);
  ui.golden.style.width = `${Math.round(st.composition.golden * 100)}%`;
  ui.goldenV.textContent = fmt(st.composition.golden, 3);
  if (document.activeElement !== ui.framing && ui.framing.value !== st.composition.framing) ui.framing.value = st.composition.framing;

  if (st.target.image) {
    const [u, v] = st.target.image;
    povMarker.hidden = false;
    povMarker.style.left = `${((u + 1) / 2) * 100}%`;
    povMarker.style.top = `${((v + 1) / 2) * 100}%`;
    povMarker.classList.toggle('marker--out', !st.target.in_frame);
    ui.inframe.textContent = st.target.in_frame
      ? `target in frame: u=${fmt(u, 3)}, v=${fmt(v, 3)}`
      : `target outside the frame: u=${fmt(u, 3)}, v=${fmt(v, 3)}`;
  } else {
    povMarker.hidden = true;
    ui.inframe.textContent = 'target is outside the camera field of view';
  }
}

// ---------------------------------------------------------------- applying the state to the scene
const tmpV = new THREE.Vector3();
const tmpDir = new THREE.Vector3();

function focalOf(fovDeg) {
  return 1 / Math.tan(THREE.MathUtils.degToRad(fovDeg) / 2);
}

function applyStateToScene(st) {
  const [x, y, z] = st.drone.pos;
  const [roll, pitchBody, yaw] = st.drone.angles;
  droneGroup.position.set(x, y, z);
  droneGroup.rotation.set(roll, pitchBody, yaw, 'ZYX'); // R = Rz * Ry * Rx, as in Drone._get_rotation_matrix

  const [tx, ty, tz] = st.target.pos;
  targetMarker.position.set(tx, ty, tz);
  targetRing.position.set(tx, ty, 0.004);
  humanGroup.position.set(tx, ty, 0);
  // The figure turns its face (+Y of the group) toward the drone.
  humanGroup.rotation.z = Math.atan2(-(x - tx), y - ty);

  const sp = sightGeo.getAttribute('position');
  sp.setXYZ(0, x, y, z);
  sp.setXYZ(1, tx, ty, tz);
  sp.needsUpdate = true;

  // Drone camera.
  const camYaw = st.camera.yaw;
  const camPitch = st.camera.pitch;
  tmpDir.set(Math.sin(camYaw) * Math.cos(camPitch), Math.cos(camYaw) * Math.cos(camPitch), -Math.sin(camPitch));
  povCamera.position.set(x, y, z).addScaledVector(tmpDir, 0.2);
  if (Math.abs(camPitch) > THREE.MathUtils.degToRad(85)) {
    povCamera.up.set(Math.sin(camYaw), Math.cos(camYaw), 0); // nearly vertical: the frame "top" follows the heading
  } else {
    povCamera.up.set(0, 0, 1);
  }
  tmpV.copy(povCamera.position).add(tmpDir);
  povCamera.lookAt(tmpV);
  povCamera.updateMatrixWorld();

  // The frame rectangle is at the target depth along the optical axis; the field-of-view pyramid is extended there too.
  let depth = st.target.distance;
  if (st.target.image && app.config) {
    const f = focalOf(st.camera.fov_deg);
    const [u, v] = st.target.image;
    const a = (u * st.camera.aspect) / f;
    const b = v / f;
    depth = st.target.distance / Math.sqrt(1 + a * a + b * b);
  }
  depth = Math.max(depth, 0.3);
  frameGroup.scale.setScalar(depth);

  frustumCamera.position.copy(povCamera.position);
  frustumCamera.quaternion.copy(povCamera.quaternion);
  if (Math.abs(frustumCamera.far - depth) > 1e-6) {
    frustumCamera.far = depth;
    frustumCamera.updateProjectionMatrix();
  }
  frustumCamera.updateMatrixWorld();
  frustumHelper.update();
}

// ---------------------------------------------------------------- render (main view + drone camera inset)
const povEl = $('pov');
const povOnlyHidden = [droneGroup, frustumHelper, frameGroup, sightLine, trailLine, planLine, planEnd];

function resizeIfNeeded() {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  const size = renderer.getSize(new THREE.Vector2());
  if (size.x !== w || size.y !== h) {
    renderer.setSize(w, h, false);
    mainCamera.aspect = w / Math.max(h, 1);
    mainCamera.updateProjectionMatrix();
  }
  return [w, h];
}

function render(now) {
  requestAnimationFrame(render);
  const [w, h] = resizeIfNeeded();
  controls.update();
  if (app.state) {
    applyStateToScene(app.state);
    updateHud(app.state, now);
  }

  renderer.setScissorTest(false);
  renderer.setViewport(0, 0, w, h);
  renderer.clear();
  renderer.render(scene, mainCamera);

  const r = povEl.getBoundingClientRect();
  if (r.width > 10 && r.height > 10) {
    const vx = r.left;
    const vy = h - r.bottom;
    renderer.setScissorTest(true);
    renderer.setScissor(vx, vy, r.width, r.height);
    renderer.setViewport(vx, vy, r.width, r.height);
    renderer.clear();
    for (const o of povOnlyHidden) o.visible = false;
    const planWasVisible = planLine.visible;
    renderer.render(scene, povCamera);
    for (const o of povOnlyHidden) o.visible = true;
    planLine.visible = planWasVisible;
    planEnd.visible = planWasVisible;
    renderer.setScissorTest(false);
  }
}

// ---------------------------------------------------------------- WebSocket
function applyConfig(cfg) {
  app.config = cfg;
  buildGround(cfg.bounds);
  buildHuman(cfg.human_height);
  buildFrame(cfg.grid, cfg.fov_deg, cfg.aspect);
  buildSvgGrid(cfg.grid);
  povCamera.fov = cfg.fov_deg;
  povCamera.aspect = cfg.aspect;
  povCamera.updateProjectionMatrix();
  frustumCamera.fov = cfg.fov_deg;
  frustumCamera.aspect = cfg.aspect;
  frustumCamera.updateProjectionMatrix();
  ui.povLabel.textContent = `drone camera · ${fmt(cfg.fov_deg, 0)}° · ${cfg.aspect.toFixed(3)}`;
  povEl.style.aspectRatio = String(cfg.aspect);
  const golden = cfg.grid.golden_x.map((v) => fmt(v, 3)).join(' / ');
  log(`config: dt=${cfg.dt} s, fov=${cfg.fov_deg}°, golden lines u=${golden}`);
}

function applyState(st) {
  if (app.epoch !== null && st.epoch !== app.epoch) {
    trailReset([]);
    log('scene reset');
  }
  app.epoch = st.epoch;
  app.state = st;
  app.states += 1;
  app.lastStateAt = performance.now();
  trailPush(st.drone.pos);
  if (document.activeElement !== ui.tx && document.activeElement !== ui.ty && document.activeElement !== ui.tz) {
    ui.tx.value = st.target.pos[0];
    ui.ty.value = st.target.pos[1];
    ui.tz.value = st.target.pos[2];
  }
}

function handleMessage(msg) {
  switch (msg.type) {
    case 'hello':
      applyConfig(msg.config);
      app.epoch = msg.state.epoch;
      trailReset(msg.trail);
      app.planVersion = msg.plan.version;
      app.planName = msg.plan.name;
      setPlan(msg.plan.path);
      applyState(msg.state);
      break;
    case 'state':
      applyState(msg);
      break;
    case 'plan':
      if (msg.version >= app.planVersion) {
        app.planVersion = msg.version;
        app.planName = msg.name;
        setPlan(msg.path);
        if (msg.name) log(`plan: ${MOVEMENT_LABELS[msg.name] || msg.name}, points ${msg.path.length}`);
      }
      break;
    case 'ack':
      log(`✓ ${msg.cmd}${msg.note ? ' — ' + msg.note : ''}`);
      break;
    case 'error':
      log(`✗ ${msg.cmd ? msg.cmd + ': ' : ''}${msg.message}`);
      break;
    default:
      break;
  }
}

function connect() {
  const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`;
  setConn(false, 'connecting…');
  const ws = new WebSocket(url);
  app.ws = ws;
  ws.onopen = () => {
    app.reconnectDelay = 500;
    setConn(true, 'connected');
    log(`WebSocket: ${url}`);
  };
  ws.onmessage = (ev) => {
    app.messages += 1;
    let msg;
    try {
      msg = JSON.parse(ev.data);
    } catch (e) {
      log('✗ invalid server message');
      return;
    }
    handleMessage(msg);
  };
  ws.onclose = () => {
    setConn(false, `no connection · retry in ${(app.reconnectDelay / 1000).toFixed(1)} s`);
    setTimeout(connect, app.reconnectDelay);
    app.reconnectDelay = Math.min(app.reconnectDelay * 2, 5000);
  };
  ws.onerror = () => ws.close();
}

function send(cmd, params = {}) {
  if (!app.ws || app.ws.readyState !== WebSocket.OPEN) {
    log('✗ no connection to the server');
    return false;
  }
  app.ws.send(JSON.stringify({ cmd, ...params }));
  return true;
}

// ---------------------------------------------------------------- controls
const num = (id, fallback) => {
  const v = parseFloat($(id).value);
  return Number.isFinite(v) ? v : fallback;
};

function commandParams(cmd) {
  const duration = num('p-duration', 3);
  if (cmd === 'push_in') return { end_distance: num('p-pushin-dist', 2), duration };
  if (cmd === 'pull_out') return { end_distance: num('p-pullout-dist', 8), duration };
  if (cmd === 'sweep') return { arc_deg: num('p-sweep-arc', 90), duration: Math.max(duration, 0.1) };
  return {};
}

for (const btn of document.querySelectorAll('button[data-cmd]')) {
  btn.addEventListener('click', () => send(btn.dataset.cmd, commandParams(btn.dataset.cmd)));
}
ui.framing.addEventListener('change', () => send('set_framing', { mode: ui.framing.value }));
$('t-apply').addEventListener('click', () => {
  send('set_target', { pos: [num('t-x', 3), num('t-y', 3), num('t-z', 1.8)] });
});

window.addEventListener('keydown', (ev) => {
  const tag = (ev.target && ev.target.tagName) || '';
  if (['INPUT', 'SELECT', 'TEXTAREA'].includes(tag)) return;
  const key = ev.key.toLowerCase();
  const map = { 1: 'push_in', 2: 'sweep', 3: 'pull_out', d: 'demo', '\u0432': 'demo', r: 'reset', '\u043a': 'reset', ' ': 'toggle_pause' }; // \u0432 and \u043a are the keys d and r on a Cyrillic keyboard layout
  const cmd = map[key];
  if (!cmd) return;
  ev.preventDefault();
  send(cmd, commandParams(cmd));
});

app.stats = () => ({
  connected: app.connected,
  messages: app.messages,
  states: app.states,
  lastStateAt: app.lastStateAt,
  epoch: app.epoch,
  planVersion: app.planVersion,
  planName: app.planName,
  trailPoints: trailCount,
  hasGL: Boolean(renderer.getContext()),
  state: app.state,
});

connect();
requestAnimationFrame(render);
