// app.js — page logic: 3D testbed twin (three.js), controls, presets, replays, validation table.
// World frame = the rig's camera/tracker frame: origin on the magnet axis, x right and y up in the top
// camera image, z up, millimetres, dish surface at z = 0. The CAD (metres, Onshape frame) is rotated
// into this frame by the steering map: UP at yaw 0 rolls toward 86 deg in the camera image.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { GIMBAL, planeFromYaw } from './sim_engine.js';

// The simulator runs on its own page (index.html) or directly inside the project website (a <div id="sim">).
const SITE = document.getElementById('sim');
const MODE_EL = SITE || document.body;
const EMBED = !!SITE || document.documentElement.classList.contains('embed');
const asset = (p) => new URL(p, import.meta.url).href;   // data and CAD paths work from either page

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const D2R = Math.PI / 180;
const CAD_MAGNET_Z = 26.775;          // magnet cube centre above the CAD origin [mm]
const CAD_DEPTH = 38.4815;            // dish surface above the magnet centre on our rig [mm] (measured)
const CAD_PITCH_Z = 27.25;            // pitch axis height in the CAD [mm]
const CAM_HEIGHT = 50.5;              // top camera lens above the dish surface [mm] (CAD)
const CAM_HALF = 17.05;               // half width of the 720 px crop at the dish [mm] (0.04736 mm/px)
const DISH_R = 29.8, DISH_H = 15.2;

// ------------------------------------------------------------------ parameters and presets
const BASE = {
  speed_up: 0.679, speed_down: 0.717, depth_mm: 38.48, Br: 1.10, cube_mm: 19.05, magnet_angle_deg: 0,
  L_mm: 3.31, w_mm: 1.40, h_um: 190, E_kPa: 8.45, M_kA: 62, arc_deg: 257, beta_deg: 45, rho: 1830, mu: 1.0,
  x0_mm: -3.5, y0_mm: 3.0, tilt_deg: 0, tilt_dir_deg: 0,
};
const SHEET = { L_mm: 3.7, w_mm: 1.5, arc_deg: 1, beta_deg: 0, speed_up: 0.68, speed_down: 0.68 };
const STEP = { type: 'box', x0: -3, x1: 3, y0: -8, y1: 8, h: 1.9 };
const rollRepeat = () => {
  const ev = []; let t = 0.3;
  for (let i = 0; i < 4; i++) { ev.push({ t, dir: 1 }, { t: t + 3.0, dir: 0 }, { t: t + 4.5, dir: -1 }, { t: t + 6.9, dir: 0 }); t += 8.4; }
  return ev;
};
const PRESETS = [
  { id: 'rig', name: 'Our rig: roll UP 3 s, then DOWN 2.4 s (repeats)', view: 'dish',
    note: 'The real setup: magnet 38.48 mm below the dish, our curled strip (calipers: L 3.31 mm, w 1.40 mm, curl 257\u00b0), Hall-calibrated pitch speeds. Same press pattern as the closed-loop runs on 5 Dec.',
    params: {}, dir: 0, yaw: 0, schedule: rollRepeat() },
  { id: 'replay_closed_loop', name: 'Replay: closed-loop rolling, 8 runs (real video)', view: 'topcam', replay: 'closed_loop',
    note: 'The rig\'s logged commands drive the simulator; the orange path and the video are the real robot. Each press restarts the simulation from the measured position (untick below to let it run open loop).' },
  { id: 'replay_steering_map', name: 'Replay: steering map at 7 yaw angles (real video)', view: 'topcam', replay: 'steering_map',
    note: 'UP 1.5 s, then DOWN back, at yaw 0, +30, +60, +90, 0, -30, -60, -90 degrees (7 different angles; 0 is run twice). The heading of each move is set only by the yaw servo.' },
  { id: 'replay_steered_20261206', name: 'Replay: steered curves + 5 mm square, 6 Dec (real video)', view: 'topcam', replay: 'steered_20261206',
    note: 'The rig on 6 Dec (firmware v3): two closed-loop curves where the magnet spins and the yaw servo turns at the same time, each undone by reversing the spin, then a 5 mm waypoint square around the magnet axis. The spin speed changed adaptively; the replay uses the logged command with the magnet speeds measured from video. Steering offset 133\u00b0 (measured that day).' },
  { id: 'curve', name: 'Steered curve: roll UP while the yaw servo turns', view: 'dish',
    note: 'Rolling and yawing together trace a curve (simulation). The rig did this on 6 Dec: see the 6 Dec replay preset.',
    params: { x0_mm: -7, y0_mm: 2 }, dir: 0, yaw: 0, schedule: [{ t: 0.3, dir: 1 }, { t: 1.3, yaw: 90 }, { t: 6.5, dir: 0 }] },
  { id: 'slalom', name: 'Cone slalom with the autopilot (simulation only)', view: 'dish',
    note: 'An autopilot uses only the gimbal\'s two inputs (yaw angle, UP/DOWN) to weave between three 3 mm posts, 6 mm off the magnet axis. It turns the yaw first, then rolls. About 11 s.',
    params: { x0_mm: -10, y0_mm: 6 }, dir: 0, yaw: 86, obstacles: [-5, 0, 5].map(cx => ({ type: 'cyl', cx, cy: 6, r: 0.6, h: 3 })),
    autopilot: [[-7.5, 6], [-5, 8.5], [-2.5, 6], [0, 3.5], [2.5, 6], [5, 8.5], [7.5, 6], [10, 6]] },
  { id: 'step_curled', name: 'Obstacle: our curled robot rolls over a 0.8 mm step', view: 'side', stepH: 0.8,
    note: 'Our robot as it is: curled, Hu et al. magnetisation, real rig settings. It rolls up and over a 0.8 mm step (4.3 t) and is blocked from 1.0 mm. Magnet sequence: UP continuously at 0.68 rev/s from t = 0.3 s, yaw held at 86\u00b0 so the rolling plane crosses the step. Raise the step height to see where it stops.',
    params: { x0_mm: -6, y0_mm: 0 }, dir: 1, yaw: 86, obstacles: [{ ...STEP }] },
  { id: 'step_ring', name: 'Obstacle: our curled robot is blocked at h = 10 t (1.85 mm)', view: 'side', stepH: 1.85,
    note: 'The rubric step (h \u2265 10 t = 1.85 mm) is taller than the curled robot itself (about 1.7 mm), so rolling cannot get it on top. In this simulation no magnetisation that keeps the robot curled clears it. Same magnet sequence: continuous UP at 0.68 rev/s, yaw 86\u00b0.',
    params: { x0_mm: -6, y0_mm: 0 }, dir: 1, yaw: 86, obstacles: [{ ...STEP }] },
  { id: 'step', name: 'Design option, not our robot: flat re-magnetised sheet tumbles over 10 t', view: 'side', stepH: 1.9,
    note: 'A proposed redesign, not the robot we have. A flat sheet magnetised straight along its length flips end over end and climbs a step 10.3 times its thickness. On top at about 1.1 s, over at about 2.4 s. Magnet sequence: from t = 0.3 s the gimbal spins UP continuously at 0.68 rev/s, yaw held at 86\u00b0. Uses our rig\'s own actuation (same magnet, 38.5 mm depth, same speed), but it needs a new, uncurled sheet; it was not built.',
    params: { ...SHEET, x0_mm: -7, y0_mm: 0 }, dir: 1, yaw: 86, obstacles: [{ ...STEP }] },
  { id: 'hu', name: 'Hu et al. 2018 robot: N52 1.45 T, 40 mm below, 1 rev/s', view: 'dish',
    note: 'The paper\'s robot (L 3.7 mm, w 1.5 mm) with the catalogue magnet. The simulator predicts about 4 mm per magnet turn.',
    params: { L_mm: 3.7, w_mm: 1.5, depth_mm: 40, Br: 1.45, speed_up: 1.0, speed_down: 1.0, x0_mm: 0, y0_mm: -6 }, dir: 1, yaw: 0 },
];

// ------------------------------------------------------------------ DOM
const $ = (id) => document.getElementById(id);
const presetSel = $('preset');
for (const p of PRESETS) presetSel.append(new Option(p.name, p.id));
const pInputs = [...document.querySelectorAll('input.p')];

// ------------------------------------------------------------------ three.js scene
const host = $('view3d');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, devicePixelRatio));
renderer.outputColorSpace = THREE.SRGBColorSpace;
host.append(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(EMBED ? 0x24101c : 0x0b0e12);
scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x30302a, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(120, -160, 300); scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.5); fill.position.set(-200, 100, -50); scene.add(fill);

const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 5000);
camera.position.set(35, -45, 35);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 0); controls.enableDamping = true; controls.update();
// Embedded in the website: a plain wheel scrolls the page; Ctrl/Cmd + wheel (or a trackpad pinch) zooms the 3D view.
if (EMBED) {
  addEventListener('wheel', e => { controls.enableZoom = e.ctrlKey || e.metaKey; }, { capture: true, passive: true });
  const hint = document.querySelector('#view3d');
  if (hint) hint.setAttribute('aria-label', '3D view: drag to orbit, Ctrl or Cmd + scroll (or pinch) to zoom, right-drag to pan');
}

// virtual top camera at the real camera's pose, image axes aligned with the tracker frame
const topCam = new THREE.PerspectiveCamera(2 * Math.atan(CAM_HALF / CAM_HEIGHT) / D2R, 1, 1, 200);
topCam.position.set(0, 0, CAM_HEIGHT); topCam.up.set(0, 1, 0); topCam.lookAt(0, 0, 0);
const topRenderer = new THREE.WebGLRenderer({ canvas: $('topcam'), antialias: true });
topRenderer.outputColorSpace = THREE.SRGBColorSpace;
topRenderer.setPixelRatio(Math.min(2, devicePixelRatio));
topRenderer.setSize(240, 240, false);

// dish (glass) with its floor top at z = 0; black marker disc over the magnet axis, as on the rig
const dish = new THREE.Group(); scene.add(dish);
const floorMat = new THREE.MeshStandardMaterial({ color: 0xd9dcdf, roughness: 0.6, transparent: true, opacity: 0.35, depthWrite: false });
const floor = new THREE.Mesh(new THREE.CylinderGeometry(DISH_R, DISH_R, 0.21, 96), floorMat);
floor.rotation.x = Math.PI / 2; floor.position.z = -0.105; floor.renderOrder = 2; dish.add(floor);
const wall = new THREE.Mesh(new THREE.CylinderGeometry(DISH_R, DISH_R, DISH_H, 96, 1, true),
  new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: 0.05, transmission: 0.9, transparent: true, opacity: 0.18, side: THREE.DoubleSide, depthWrite: false }));
wall.rotation.x = Math.PI / 2; wall.position.z = DISH_H / 2 - 0.21; dish.add(wall);
const marker = new THREE.Mesh(new THREE.CircleGeometry(1.9, 48), new THREE.MeshBasicMaterial({ color: 0x111111 }));
marker.position.z = 0.002; dish.add(marker);
const grid = new THREE.PolarGridHelper(25, 8, 5, 64, 0x3a4656, 0x26303c); grid.rotation.x = Math.PI / 2; grid.position.z = 0.003; dish.add(grid);

// magnet (our own N/S cube, at the simulated depth) on yaw + pitch groups
const yawG = new THREE.Group(); scene.add(yawG);
const pitchG = new THREE.Group(); yawG.add(pitchG);
const magN = new THREE.Mesh(new THREE.BoxGeometry(0.5, 1, 1), new THREE.MeshStandardMaterial({ color: 0xd33a3a, metalness: 0.5, roughness: 0.35 }));
const magS = new THREE.Mesh(new THREE.BoxGeometry(0.5, 1, 1), new THREE.MeshStandardMaterial({ color: 0x3a66cc, metalness: 0.5, roughness: 0.35 }));
magN.position.x = 0.25; magS.position.x = -0.25; pitchG.add(magN, magS);
function setCube(a) { pitchG.scale.setScalar(a); }

// CAD testbed (rotated into the camera frame); its Yaw and Pitch nodes follow the simulation
const cad = { root: new THREE.Group(), yaw: null, pitch: null, yawZ0: 0 };
cad.root.rotation.z = GIMBAL.YAW_OFFSET * D2R;
cad.root.position.z = -(CAD_MAGNET_Z + CAD_DEPTH);
scene.add(cad.root);
const loader = new GLTFLoader(); loader.setMeshoptDecoder(MeshoptDecoder);
loader.load(asset('cad/testbed.gltf.json'), (g) => {
  const s = g.scene; s.scale.setScalar(1000);
  s.traverse((o) => {
    if (o.name === 'Yaw') cad.yaw = o;
    if (o.name === 'Pitch') cad.pitch = o;
    if (['PetriDish', 'MicrorobotCAD', 'MagnetCubeCAD'].includes(o.name)) o.visible = false;
    if (o.isMesh) {
      o.material.side = THREE.DoubleSide;
      // see-through platform and base, so the magnet under the dish stays visible
      let p = o; while (p && !['Part 1', 'Base', 'Magnet mount'].includes(p.name)) p = p.parent;
      if (p) { o.material = o.material.clone(); o.material.transparent = true; o.material.opacity = p.name === 'Magnet mount' ? 0.3 : 0.22; }
      if (o.material.transparent) o.material.depthWrite = false;
    }
  });
  cad.yawZ0 = cad.yaw ? cad.yaw.position.z : 0;
  cad.root.add(s); $('loading').remove();
}, undefined, (e) => { $('loading').textContent = 'Testbed CAD could not load (' + e.message + '); the simulation still runs.'; });

// robot ribbon mesh (N nodes x 4 vertices), recoloured by magnetisation direction
let robot = null;
function makeRobot(N) {
  if (robot) { scene.remove(robot); robot.geometry.dispose(); }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(N * 4 * 3), 3));
  g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(N * 4 * 3), 3));
  const idx = [];
  for (let i = 0; i < N - 1; i++) {
    const a = i * 4, b = (i + 1) * 4;
    for (let k = 0; k < 4; k++) { const k1 = (k + 1) % 4; idx.push(a + k, b + k, b + k1, a + k, b + k1, a + k1); }
  }
  idx.push(0, 2, 1, 0, 3, 2); const e = (N - 1) * 4; idx.push(e, e + 1, e + 2, e, e + 2, e + 3);
  g.setIndex(idx);
  robot = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.55, side: THREE.DoubleSide }));
  robot.frustumCulled = false; robot.renderOrder = 3;
  scene.add(robot);
}
const tmpC = new THREE.Color();
function updateRobot(f) {
  const N = f.nodes.length / 3;
  if (!robot || robot.geometry.attributes.position.count !== N * 4) makeRobot(N);
  const P = robot.geometry.attributes.position.array, C = robot.geometry.attributes.color.array;
  const w = f.params.w_mm / 2, h = Math.max(0.04, f.params.h_um * 1e-3 / 2);
  const pl = f.plane * D2R, nx = -Math.sin(pl), ny = Math.cos(pl);
  const showM = $('showM').checked;
  for (let i = 0; i < N; i++) {
    const a = Math.max(0, i - 1), b = Math.min(N - 1, i + 1);
    let tx = f.nodes[3 * b] - f.nodes[3 * a], ty = f.nodes[3 * b + 1] - f.nodes[3 * a + 1], tz = f.nodes[3 * b + 2] - f.nodes[3 * a + 2];
    const tl = Math.hypot(tx, ty, tz) || 1; tx /= tl; ty /= tl; tz /= tl;
    // thickness direction = t x n (lies in the rolling plane, normal to the sheet)
    const bx = ty * 0 - tz * ny, by = tz * nx - tx * 0, bz = tx * ny - ty * nx;
    const px = f.nodes[3 * i] * 1e3, py = f.nodes[3 * i + 1] * 1e3, pz = f.nodes[3 * i + 2] * 1e3;
    const corners = [[w, h], [-w, h], [-w, -h], [w, -h]];
    if (showM) tmpC.setHSL(((f.ang[i] / (2 * Math.PI)) % 1 + 1) % 1, 0.75, 0.55); else tmpC.set(0x5a4636);
    for (let k = 0; k < 4; k++) {
      const [cw, ch] = corners[k], j = (i * 4 + k) * 3;
      P[j] = px + cw * nx + ch * bx; P[j + 1] = py + cw * ny + ch * by; P[j + 2] = pz + ch * bz;
      C[j] = tmpC.r; C[j + 1] = tmpC.g; C[j + 2] = tmpC.b;
    }
  }
  robot.geometry.attributes.position.needsUpdate = true; robot.geometry.attributes.color.needsUpdate = true;
  robot.geometry.computeVertexNormals();
}

// thick polyline trails with breaks (Line2), rebuilt lazily once per rendered frame
const lineMats = [];
class Trail {
  constructor(color, z) { this.mat = new LineMaterial({ color, linewidth: 3, worldUnits: false }); lineMats.push(this.mat); this.z = z; this.segs = []; this.cur = null; this.dirty = false; }
  add(x, y) {
    if (this.cur && this.cur.pts.length >= 3 * 1500) { const n = this.cur.pts.length; const lx = this.cur.pts[n - 3], ly = this.cur.pts[n - 2]; this.cur = null; this.add(lx, ly); }
    if (!this.cur) { this.cur = { pts: [], obj: null }; this.segs.push(this.cur); }
    this.cur.pts.push(x, y, this.z); this.dirty = true;
  }
  brk() { this.cur = null; }
  clear() { for (const sg of this.segs) if (sg.obj) { scene.remove(sg.obj); sg.obj.geometry.dispose(); } this.segs = []; this.cur = null; }
  sync() {
    if (!this.dirty) return; this.dirty = false;
    for (const sg of this.segs) {
      if (sg.pts.length < 6 || sg.n === sg.pts.length) continue;
      if (sg.obj) { scene.remove(sg.obj); sg.obj.geometry.dispose(); }
      const g = new LineGeometry(); g.setPositions(sg.pts);
      sg.obj = new Line2(g, this.mat); sg.obj.frustumCulled = false; sg.obj.renderOrder = 4; scene.add(sg.obj); sg.n = sg.pts.length;
    }
  }
}
const simTrail = new Trail(0x2b7bff, 0.06), realTrail = new Trail(0xff8a00, 0.07);
let simPts = [];

// field arrows on the dish (instanced), from the same 2x2x2-dipole magnet model
const ARW = (() => {
  const shaft = new THREE.CylinderGeometry(0.06, 0.06, 1.1, 6); shaft.translate(0, 0.55, 0);
  const head = new THREE.ConeGeometry(0.2, 0.5, 8); head.translate(0, 1.35, 0);
  const pos = [...shaft.toNonIndexed().attributes.position.array, ...head.toNonIndexed().attributes.position.array];
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.computeVertexNormals();
  return g;
})();
const GRID = []; for (let x = -15; x <= 15.01; x += 2.5) for (let y = -15; y <= 15.01; y += 2.5) GRID.push([x, y]);
const arrows = new THREE.InstancedMesh(ARW, new THREE.MeshBasicMaterial(), GRID.length);
arrows.frustumCulled = false; scene.add(arrows);
const KMU = 1e-7, MU0 = 4e-7 * Math.PI;
function fieldAt(x, y, z, f, out) {          // world mm -> B [T], magnet model as in sim_engine.js
  const a = f.params.cube_mm * 1e-3, mtot = f.params.Br * a ** 3 / MU0, k = 2, m = mtot / 8;
  const pl = f.plane * D2R, ux = Math.cos(pl), uy = Math.sin(pl), ca = Math.cos(f.alpha), sa = Math.sin(f.alpha);
  const mx = m * ca * ux, my = m * ca * uy, mz = m * sa;
  let Bx = 0, By = 0, Bz = 0;
  for (let i = 0; i < 2; i++) for (let j = 0; j < 2; j++) for (let l = 0; l < 2; l++) {
    const q = [((i + 0.5) / k - 0.5) * a, ((j + 0.5) / k - 0.5) * a, ((l + 0.5) / k - 0.5) * a];
    const qs = q[0] * ca - q[2] * sa, qz = q[0] * sa + q[2] * ca;          // pitch about the plane normal
    const sx = qs * ux - q[1] * uy, sy = qs * uy + q[1] * ux, sz = -f.params.depth_mm * 1e-3 + qz;
    const rx = x * 1e-3 - sx, ry = y * 1e-3 - sy, rz = z * 1e-3 - sz;
    const r2 = rx * rx + ry * ry + rz * rz, r = Math.sqrt(r2), mr = mx * rx + my * ry + mz * rz;
    const i5 = 1 / (r2 * r2 * r), i3 = 1 / (r2 * r);
    Bx += KMU * (3 * mr * rx * i5 - mx * i3); By += KMU * (3 * mr * ry * i5 - my * i3); Bz += KMU * (3 * mr * rz * i5 - mz * i3);
  }
  out[0] = Bx; out[1] = By; out[2] = Bz; return out;
}
const M4 = new THREE.Matrix4(), Q = new THREE.Quaternion(), V = new THREE.Vector3(), Y = new THREE.Vector3(0, 1, 0), S1 = new THREE.Vector3(1, 1, 1);
const fb = [0, 0, 0], PV = new THREE.Vector3();
function updateArrows(f) {
  arrows.visible = $('showField').checked && view !== 'side'; if (!arrows.visible) return;
  for (let i = 0; i < GRID.length; i++) {
    const [x, y] = GRID[i]; fieldAt(x, y, 0.3, f, fb);
    const B = Math.hypot(...fb); V.set(fb[0] / B, fb[1] / B, fb[2] / B); Q.setFromUnitVectors(Y, V);
    M4.compose(PV.set(x, y, 0.3), Q, S1); arrows.setMatrixAt(i, M4);
    const s = Math.min(1, Math.max(0, (Math.log10(B * 1e3) - 0.5) / 1.5));          // ~3 mT .. 100 mT
    tmpC.setHSL(0.62 - 0.55 * s, 0.85, 0.45 + 0.15 * s); arrows.setColorAt(i, tmpC);
  }
  arrows.instanceMatrix.needsUpdate = true; if (arrows.instanceColor) arrows.instanceColor.needsUpdate = true;
}

// rolling plane indicator
const planeMesh = new THREE.Mesh(new THREE.PlaneGeometry(14, 5), new THREE.MeshBasicMaterial({ color: 0x4ea1ff, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false }));
scene.add(planeMesh);
const headArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 4, 0x4ea1ff, 0.9, 0.5); scene.add(headArrow);

// obstacles and waypoints
const obstGroup = new THREE.Group(); scene.add(obstGroup);
let obstH = 0, obstX1 = 0;
function drawObstacles(list, wps) {
  obstGroup.clear();
  const box = (list || []).find(o => o.type === 'box'); obstH = box ? box.h : 0; obstX1 = box ? box.x1 : 0;
  for (const o of list || []) {
    if (o.type === 'box') {
      const m = new THREE.Mesh(new THREE.BoxGeometry(o.x1 - o.x0, o.y1 - o.y0, o.h), new THREE.MeshStandardMaterial({ color: 0x8c8c8c, roughness: 0.8 }));
      m.position.set((o.x0 + o.x1) / 2, (o.y0 + o.y1) / 2, o.h / 2); obstGroup.add(m);
    } else if (o.type === 'cyl') {
      const g = new THREE.Group();
      const c = new THREE.Mesh(new THREE.CylinderGeometry(o.r, o.r, o.h, 32), new THREE.MeshStandardMaterial({ color: 0xff6a13, roughness: 0.6 }));
      const band = new THREE.Mesh(new THREE.CylinderGeometry(o.r * 1.01, o.r * 1.01, o.h * 0.18, 32), new THREE.MeshStandardMaterial({ color: 0xffffff }));
      c.rotation.x = band.rotation.x = Math.PI / 2; c.position.z = o.h / 2; band.position.z = o.h * 0.62;
      g.add(c, band); g.position.set(o.cx, o.cy, 0); obstGroup.add(g);
    }
  }
  for (const [x, y] of wps || []) {
    const r = new THREE.Mesh(new THREE.RingGeometry(0.35, 0.5, 24), new THREE.MeshBasicMaterial({ color: 0x41b883, side: THREE.DoubleSide }));
    r.position.set(x, y, 0.02); obstGroup.add(r);
  }
}

// ------------------------------------------------------------------ simulation worker
let worker, workerReady = false;
const onMsg = (ev) => { workerReady = true; handleFrame(ev.data); };
try {
  worker = new Worker(new URL('./sim_worker.js', import.meta.url), { type: 'module' });
  worker.onmessage = onMsg;
  worker.onerror = async (e) => {
    if (workerReady) return showErr('Simulation worker error: ' + (e.message || e));
    // the worker did not start (old browser or blocked module worker): run the simulation on the page instead
    const { createHost } = await import('./sim_host.js');
    const h = createHost((m) => onMsg({ data: m }));
    worker = { postMessage: (m) => h.handle(m) };
    if (cur) loadPreset(cur.id);
  };
} catch (e) {
  const { createHost } = await import('./sim_host.js');
  const h = createHost((m) => onMsg({ data: m }));
  worker = { postMessage: (m) => h.handle(m) };
}
const send = (m) => worker.postMessage(m);
function showErr(msg) { const e = $('err'); e.hidden = false; e.textContent = msg; }
if (location.protocol === 'file:') showErr('Open this page through a web server (GitHub Pages, or `python3 -m http.server` in this folder): browsers block modules from file:// pages.');

// ------------------------------------------------------------------ state, presets, replays
let last = null, cur = null, paused = false, replayData = null, view = 'dish', realK = -1, replayEnded = false;
const replays = {};
async function getReplay(id) {
  if (!replays[id]) replays[id] = await (await fetch(asset(`data/replay_${id}.json`))).json();
  return replays[id];
}
function formParams() {
  const p = {}; for (const el of pInputs) p[el.id] = parseFloat(el.value); return p;
}
function fillForm(p) { for (const el of pInputs) if (el.id in p) el.value = p[el.id]; }

async function loadPreset(id) {
  cur = PRESETS.find(p => p.id === id) || PRESETS[0];
  const hasStep = (cur.obstacles || []).some(o => o.type === 'box');
  $('stepRow').hidden = !hasStep;
  if (hasStep) { const h = parseFloat($('stepH').value); for (const o of cur.obstacles) if (o.type === 'box' && h > 0) o.h = h; }
  presetSel.value = cur.id; replayEnded = false; $('replayEndMsg').textContent = '';
  fillForm({ ...BASE, ...(cur.params || {}) });
  const tmm = parseFloat($('h_um').value) / 1000, hs = parseFloat($('stepH').value);
  $('presetNote').textContent = (hasStep ? `Step h = ${hs.toFixed(2)} mm = ${(hs / tmm).toFixed(1)} t (t = ${tmm.toFixed(3)} mm). ` : '') + (cur.note || '');
  simTrail.clear(); realTrail.clear(); simPts = []; last = null; realK = -1;
  drawObstacles(cur.obstacles, cur.autopilot);
  const video = $('realVideo');
  if (cur.replay) {
    replayData = await getReplay(cur.replay);
    $('realCol').hidden = false; $('replayBar').hidden = false;
    video.src = asset(`data/${replayData.video}`); video.currentTime = replayData.rows[0][0];
    send({ cmd: 'replay', params: formParams(), rows: replayData.rows, reanchor: $('reanchor').checked, yaw_offset: replayData.yaw_offset_deg });
  } else {
    replayData = null; $('realCol').hidden = true; $('replayBar').hidden = true; video.removeAttribute('src');
    send({ cmd: 'init', params: formParams(), obstacles: cur.obstacles || [], dir: cur.dir || 0, gimbal_yaw: cur.yaw || 0,
           schedule: cur.schedule, autopilot: cur.autopilot });
  }
  setPaused(false);
  syncSimple();
  for (const b of document.querySelectorAll('#quick button')) b.classList.toggle('on', b.dataset.preset === cur.id);
  setView(cur.view || 'dish');
  $('yaw').value = cur.replay ? replayData.rows[0][5] : (cur.yaw || 0); $('yawOut').value = $('yaw').value;
}
const pickPreset = (id) => { const p = PRESETS.find(q => q.id === id); if (p && p.stepH) $('stepH').value = p.stepH; loadPreset(id); };
presetSel.onchange = () => { pickPreset(presetSel.value); presetSel.blur(); };
$('btnReset').onclick = () => loadPreset(cur.id);
$('stepH').onchange = () => { $('stepH').value = Math.min(5, Math.max(0.1, parseFloat($('stepH').value) || 1.9)); loadPreset(cur.id); };
$('reanchor').onchange = () => cur && cur.replay && loadPreset(cur.id);
function setPaused(on) {
  paused = on; send({ cmd: 'pause', on }); $('btnPause').textContent = $('sPause').textContent = on ? 'Play' : 'Pause';
  const v = $('realVideo'); if (on) v.pause();
}
$('btnPause').onclick = () => { if (replayEnded) loadPreset(cur.id); else setPaused(!paused); };
$('btnClear').onclick = () => { simTrail.clear(); simPts = []; };
$('timeScale').onchange = () => send({ cmd: 'speed', scale: parseFloat($('timeScale').value) });
$('btnCsv').onclick = () => {
  const rows = ['t_s,x_mm,y_mm,z_mm', ...simPts.map(p => p.map(v => v.toFixed(4)).join(','))];
  const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([rows.join('\n')], { type: 'text/csv' }));
  a.download = `sim_path_${cur.id}.csv`; a.click();
};
for (const el of pInputs) el.addEventListener('change', () => {
  let v = parseFloat(el.value); if (!Number.isFinite(v)) { el.value = el.defaultValue; return; }
  if (el.min !== '') v = Math.max(parseFloat(el.min), v); if (el.max !== '') v = Math.min(parseFloat(el.max), v); el.value = v;
  send({ cmd: 'set', params: { [el.id]: v } });
  if (['L_mm', 'w_mm', 'h_um', 'arc_deg', 'beta_deg', 'rho', 'M_kA', 'x0_mm', 'y0_mm'].includes(el.id)) { simTrail.brk(); }
});

// manual gimbal control (stops presets/replays, like taking the rig's keyboard)
function manual() { if (cur && (cur.replay || cur.schedule || cur.autopilot)) { $('presetNote').textContent = 'Manual control: preset stopped. Press Reset to run it again.'; $('realCol').hidden = true; $('replayBar').hidden = true; replayData = null; } }
const pitch = (d) => { manual(); send({ cmd: 'pitch', dir: d }); };
const yawHold = (s) => { manual(); send({ cmd: 'yawHold', sign: s }); };
const bindHold = (id, on, off) => {
  const el = $(id);
  el.addEventListener('pointerdown', (e) => { e.preventDefault(); el.classList.add('active'); on(); });
  for (const ev of ['pointerup', 'pointerleave', 'pointercancel']) el.addEventListener(ev, () => { if (el.classList.contains('active')) { el.classList.remove('active'); off(); } });
};
bindHold('padUp', () => pitch(1), () => pitch(0));
bindHold('padDown', () => pitch(-1), () => pitch(0));
bindHold('padLeft', () => yawHold(-1), () => yawHold(0));
bindHold('padRight', () => yawHold(1), () => yawHold(0));
$('padStop').onclick = () => { pitch(0); yawHold(0); };

// ------------------------------------------------------------------ simple mode (demo cards, pad, three sliders)
function setMode(simple) {
  MODE_EL.classList.toggle('simple', simple);
  $('modeSimple').classList.toggle('on', simple); $('modeAdv').classList.toggle('on', !simple);
  $('modeSimple').setAttribute('aria-pressed', simple); $('modeAdv').setAttribute('aria-pressed', !simple);
  try { localStorage.setItem('simMode', simple ? 'simple' : 'adv'); } catch (e) { /* storage blocked */ }
  if (last) readouts(last);
}
$('modeSimple').onclick = () => setMode(true);
$('modeAdv').onclick = () => setMode(false);
setMode((() => { try { return localStorage.getItem('simMode') !== 'adv'; } catch (e) { return true; } })());
for (const b of document.querySelectorAll('#quick button')) b.onclick = () => pickPreset(b.dataset.preset);
$('sPause').onclick = () => $('btnPause').click();
$('sReset').onclick = () => loadPreset(cur.id);
for (const b of document.querySelectorAll('#sPad [data-hold]')) b.id = 'sPad_' + b.dataset.hold;
bindHold('sPad_up', () => pitch(1), () => pitch(0));
bindHold('sPad_down', () => pitch(-1), () => pitch(0));
bindHold('sPad_left', () => yawHold(-1), () => yawHold(0));
bindHold('sPad_right', () => yawHold(1), () => yawHold(0));
$('sPad_stop').onclick = () => { pitch(0); yawHold(0); };
// each slider writes the matching full-mode input(s) and fires their change handler, so both modes stay in step
const SLIDERS = [
  { el: 'sSpeed', out: 'sSpeedOut', ids: ['speed_up', 'speed_down'], fmt: v => `${v.toFixed(2)} rev/s` },
  { el: 'sDepth', out: 'sDepthOut', ids: ['depth_mm'], fmt: v => `${v.toFixed(1)} mm` },
  { el: 'sLen', out: 'sLenOut', ids: ['L_mm'], fmt: v => `${v.toFixed(2)} mm` },
];
function syncSimple() {
  for (const s of SLIDERS) {
    const v = s.ids.reduce((a, id) => a + parseFloat($(id).value), 0) / s.ids.length;
    $(s.el).value = v; $(s.out).value = s.fmt(v);
  }
}
function setInputs(vals) {
  for (const [id, v] of Object.entries(vals)) { $(id).value = v; $(id).dispatchEvent(new Event('change')); }
  syncSimple();
}
for (const s of SLIDERS) {
  $(s.el).oninput = () => { $(s.out).value = s.fmt(parseFloat($(s.el).value)); };
  $(s.el).onchange = () => setInputs(Object.fromEntries(s.ids.map(id => [id, parseFloat($(s.el).value)])));
}
$('sDefaults').onclick = () => setInputs({ speed_up: BASE.speed_up, speed_down: BASE.speed_down, depth_mm: BASE.depth_mm, L_mm: BASE.L_mm });
$('yaw').oninput = () => { $('yawOut').value = $('yaw').value; manual(); send({ cmd: 'yaw', yaw: parseFloat($('yaw').value) }); };
const keyMap = { ArrowUp: ['p', 1], ArrowDown: ['p', -1], ArrowLeft: ['y', -1], ArrowRight: ['y', 1] };
const held = new Set();
const typing = (el) => el.matches('select, textarea, input:not([type=range]):not([type=checkbox])');
// On the website the arrow keys scroll the page, so they drive the gimbal only while the pointer or focus is on the simulator.
const keysOn = () => !SITE || SITE.matches(':hover') || SITE.contains(document.activeElement);
addEventListener('keydown', (e) => {
  if (!keysOn() || typing(e.target) || e.ctrlKey || e.metaKey || e.altKey) return;
  if (keyMap[e.key]) { e.preventDefault(); if (held.has(e.key)) return; held.add(e.key); const [k, s] = keyMap[e.key]; k === 'p' ? pitch(s) : yawHold(s); }
  else if (e.key === ' ') { if (e.target.matches('button')) return; e.preventDefault(); if (!e.repeat) $('btnPause').click(); }
  else if ((e.key === 'r' || e.key === 'R') && !e.repeat) loadPreset(cur.id);
});
addEventListener('blur', () => { for (const k of [...held]) { held.delete(k); const [kk] = keyMap[k]; kk === 'p' ? pitch(0) : yawHold(0); } });
addEventListener('keyup', (e) => {
  if (!keyMap[e.key] || !held.has(e.key)) return; held.delete(e.key);
  const [k] = keyMap[e.key]; k === 'p' ? pitch(0) : yawHold(0);
});

// views
function setView(v) {
  view = v;
  for (const b of document.querySelectorAll('.views button')) b.classList.toggle('on', b.dataset.view === v);
  const c = last ? last.com.map(x => x * 1e3) : [0, 0, 0];
  if (v === 'testbed') { camera.position.set(170, -230, 120); controls.target.set(0, 0, -30); }
  else if (v === 'dish') { camera.position.set(c[0] + 26, c[1] - 34, 24); controls.target.set(c[0] * 0.5, c[1] * 0.5, 0); }
  else if (v === 'topcam') { camera.position.set(0, -0.001, CAM_HEIGHT); controls.target.set(0, 0, 0); camera.fov = topCam.fov; }
  if (v !== 'topcam') camera.fov = 40;
  camera.updateProjectionMatrix(); controls.update();
}
for (const b of document.querySelectorAll('.views button')) b.onclick = () => setView(b.dataset.view);

// ------------------------------------------------------------------ frames from the simulation
function handleFrame(f) {
  if (f.type === 'error') return showErr(f.msg);
  if (f.type === 'replayEnd') { replayEnded = true; setPaused(true); $('replayEndMsg').textContent = ' End of the log: press Play or Reset to run it again.'; return; }
  if (f.type !== 'frame') return;
  last = f;
  for (const p of f.trail) {
    if (p === null) { simTrail.brk(); continue; }
    simTrail.add(p[1], p[2]); simPts.push(p); if (simPts.length > 200000) simPts.splice(0, 50000);
  }
  if (f.replay && replayData) {
    const R = replayData.rows;
    if (f.replay.k < realK) { realTrail.clear(); realK = -1; }
    for (let k = realK + 1; k <= f.replay.k && k < R.length; k++) { if (R[k][3]) realTrail.add(R[k][1], R[k][2]); else realTrail.brk(); }
    realK = Math.max(realK, f.replay.k);
  }
}

function readouts(f) {
  const st = f.stats, c = f.com.map(v => v * 1e3);
  const B = Math.hypot(...fieldAt(c[0], c[1], c[2], f, fb)) * 1e3;
  const motionHead = (() => { const n = simPts.length; if (n < 20) return NaN; const a = simPts[n - 20], b = simPts[n - 1]; return Math.hypot(b[1] - a[1], b[2] - a[2]) > 0.2 ? Math.atan2(b[2] - a[2], b[1] - a[1]) / D2R : NaN; })();
  const fmt = (v, d = 2) => Number.isFinite(v) ? v.toFixed(d) : '–';
  const rows = [
    ['h', 'Gimbal'],
    ['Time', `${fmt(f.t, 2)} s`],
    ['Pitch', f.omega_rev > 0 ? `UP ${fmt(f.omega_rev)} rev/s` : f.omega_rev < 0 ? `DOWN ${fmt(-f.omega_rev)} rev/s` : 'stopped'],
    ['Magnet turns', fmt(f.alpha / (2 * Math.PI), 2), 'a'],
    ['Yaw command', `${fmt(f.yaw, 1)}°`],
    ['Rolling plane heading', `${fmt(((f.plane % 360) + 540) % 360 - 180, 1)}°`, 'a'],
    ['h', 'Robot'],
    ['Position x, y', `${fmt(c[0])}, ${fmt(c[1])} mm`],
    ['Height of centre', `${fmt(c[2])} mm`, 'a'],
    ['Heading of motion', Number.isFinite(motionHead) ? `${fmt(motionHead, 0)}°` : '–', 'a'],
    ['h', 'Last 2 s'],
    ['Speed', `${fmt(st.speed_mm_s)} mm/s`, 'b'],
    ['Distance per magnet turn', `${fmt(st.mm_per_turn)} mm`, 'b'],
    ['Slip at contact', Number.isFinite(st.slip_ratio) && st.disp_mm > 0.3 ? `${fmt(100 * st.slip_ratio, 1)} %` : '–', 'a'],
    ['Body revolutions', fmt(st.body_rev, 2), 'a'],
    ['Rig measured (5 Dec, EXPERIMENT)', '4.7 UP / 5.9 DOWN mm/turn'],
    ...(obstH ? [['h', 'Obstacle'], ['Step height h', `${fmt(obstH, 2)} mm`], ['Sheet thickness t', `${fmt(f.params.h_um * 1e-3, 3)} mm`], ['h / t', `${fmt(obstH / (f.params.h_um * 1e-3), 1)}`],
      ['Robot past the step', c[0] > obstX1 && c[2] < 1.2 ? 'yes' : 'not yet']] : []),
    ['h', 'Field', 'a'],
    ['|B| at the robot', `${fmt(B, 1)} mT`, 'a'],
    ['Sideways pull to axis', `${fmt(Math.abs(f.Fy) * 1e6, 1)} µN`, 'a'],
    ['h', 'Solver', 'a'],
    ['Time step', `${fmt(f.dt * 1e6, 1)} µs`, 'a'],
    ['Speed vs real time', `${fmt(f.rtf, 2)}×`, 'a'],
  ];
  const simple = MODE_EL.classList.contains('simple');
  $('ro').innerHTML = rows.filter(r => !(simple && r[2] === 'a'))
    .map(r => r[0] === 'h' ? `<tr class="h"><td colspan="2">${r[1]}</td></tr>` : `<tr${r[2] === 'b' ? ' class="big"' : ''}><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('');
  if (document.activeElement !== $('yaw')) { $('yaw').value = Math.round(f.yaw); $('yawOut').value = Math.round(f.yaw); }
  $('hud').textContent = `${cur ? cur.name : ''}  |  t = ${fmt(f.t, 2)} s${paused ? '  (paused)' : ''}`;
  if (f.replay && replayData) {
    const R = replayData.rows; let k = f.replay.k; while (k > 0 && !R[k][3]) k--;
    const err = R[k][3] ? Math.hypot(c[0] - R[k][1], c[1] - R[k][2]) : NaN;
    $('replayInfo').textContent = `Log time ${fmt(f.replay.t, 1)} / ${fmt(R[R.length - 1][0], 1)} s, moves ${f.replay.moves}. Sim vs real position now: ${fmt(err)} mm.`;
  }
}

// ------------------------------------------------------------------ render loop
function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
  for (const m of lineMats) m.resolution.set(w, h);
}
addEventListener('resize', resize); new ResizeObserver(resize).observe(host); resize();
let tRead = 0;
function animate(now) {
  requestAnimationFrame(animate);
  const f = last;
  if (f) {
    updateRobot(f);
    const pl = f.plane * D2R, c = f.com.map(v => v * 1e3);
    yawG.position.set(0, 0, -f.params.depth_mm); yawG.rotation.z = pl; pitchG.rotation.y = -f.alpha; setCube(f.params.cube_mm);
    if (cad.yaw) { cad.yaw.rotation.z = -f.yaw * D2R; cad.yaw.position.z = cad.yawZ0 - (f.params.depth_mm - CAD_DEPTH) / 1000; }
    if (cad.pitch) cad.pitch.rotation.y = -f.alpha;
    planeMesh.visible = headArrow.visible = $('showPlane').checked;
    planeMesh.position.set(c[0], c[1], 2.5); planeMesh.rotation.set(Math.PI / 2, pl, 0, 'ZXY');
    planeMesh.rotation.set(0, 0, 0); planeMesh.rotateZ(pl); planeMesh.rotateX(Math.PI / 2);
    headArrow.position.set(c[0], c[1], 0.1);
    headArrow.setDirection(V.set(Math.cos(pl) * (f.dir < 0 ? -1 : 1), Math.sin(pl) * (f.dir < 0 ? -1 : 1), 0));
    updateArrows(f);
    if (view === 'follow') { const d = camera.position.clone().sub(controls.target); controls.target.set(c[0], c[1], c[2]); camera.position.copy(controls.target).add(d.lengthSq() > 2500 ? d.setLength(14) : d); }
    if (view === 'side') {
      const nx = -Math.sin(pl), ny = Math.cos(pl);
      controls.target.set(c[0], c[1], 1.2); camera.position.set(c[0] - 16 * nx, c[1] - 16 * ny, 2.0);
    }
    if (now - tRead > 120) { readouts(f); tRead = now; }
    const v = $('realVideo');
    if (replayData && f.replay && v.readyState >= 2) {
      const want = f.replay.t, sc = parseFloat($('timeScale').value);
      if (paused) { if (!v.paused) v.pause(); if (Math.abs(v.currentTime - want) > 0.08) v.currentTime = want; }
      else {
        v.playbackRate = Math.max(0.0625, sc * f.rtf);
        if (Math.abs(v.currentTime - want) > 0.3) v.currentTime = want;
        if (v.paused) v.play().catch(() => {});
      }
    }
  }
  cad.root.visible = $('showCad').checked;
  simTrail.sync(); realTrail.sync();
  controls.update();
  renderer.render(scene, camera);
  $('inset').hidden = !$('showInset').checked;
  if ($('showInset').checked) {        // what the rig's top camera would see: opaque dish, no overlays
    const keep = [cad.root.visible, arrows.visible, planeMesh.visible, headArrow.visible, floorMat.opacity, wall.visible, grid.visible];
    cad.root.visible = arrows.visible = planeMesh.visible = headArrow.visible = wall.visible = grid.visible = false; floorMat.opacity = 1;
    topRenderer.render(scene, topCam);
    [cad.root.visible, arrows.visible, planeMesh.visible, headArrow.visible, floorMat.opacity, wall.visible, grid.visible] = keep;
  }
}
requestAnimationFrame(animate);

// ------------------------------------------------------------------ validation table
(async () => {
  try {
    if (!$('valTable')) return;
    const v = await (await fetch(asset('data/replay_validation.json'))).json();
    const name = { steering_map: 'Steering map, 7 yaw angles from -90 to +90\u00b0 (UP and DOWN)', closed_loop: 'Closed-loop rolling, yaw 0 (UP and DOWN)', steered_20261206: '6 Dec (taped dish): closed-loop curves with spin + yaw together, 5 mm square' };
    const all = v.runs.flatMap(r => r.moves.filter(m => m.real_len > 1));
    const mean = a => a.reduce((x, y) => x + y, 0) / a.length;
    const row = (label, ms) => `<tr><td>${label}</td><td>${ms.length}</td><td>${mean(ms.map(m => m.real_len)).toFixed(2)}</td><td>${mean(ms.map(m => m.sim_len)).toFixed(2)}</td>
      <td>${mean(ms.map(m => m.len_err_pct)).toFixed(1)} %</td><td>${mean(ms.map(m => Math.abs(m.len_err_pct))).toFixed(1)} %</td>
      <td>${Math.sqrt(mean(ms.map(m => m.heading_err_deg ** 2))).toFixed(1)}°</td><td>${mean(ms.map(m => m.endpoint_err_mm)).toFixed(2)}</td></tr>`;
    let html = `<table class="val"><thead><tr><th>Condition</th><th>Moves</th><th>Real distance (mm)</th><th>Sim distance (mm)</th><th>Mean error</th><th>Mean |error|</th><th>Heading error (rms)</th><th>End-point error (mm)</th></tr></thead><tbody>`;
    for (const r of v.runs) {
      const ms = r.moves.filter(m => m.real_len > 1);
      html += row(name[r.id] || r.id, ms);
      html += row('&nbsp;&nbsp;UP only', ms.filter(m => m.dir > 0)) + row('&nbsp;&nbsp;DOWN only', ms.filter(m => m.dir < 0));
    }
    html += row('<b>All moves</b>', all) + '</tbody></table>';
    html += `<p class="note">Error = simulated minus measured. Moves shorter than 1 mm (a final correction) are left out.
      5 Dec runs: bare dish, each move at its press yaw and the Hall-calibrated speeds. 6 Dec run: replayed row by row (yaw and adaptive spin speed change during a press) with that day's steering offset (133&deg;) and the video-measured magnet speeds. Our Python simulator and this browser engine agree to 0.1% (measured strip: 4.407 vs 4.407 and 4.366 vs 4.366 mm per magnet turn).</p>`;
    $('valTable').innerHTML = html;
  } catch (e) { if ($('valTable')) $('valTable').textContent = 'Validation data not found (data/replay_validation.json).'; }
})();

loadPreset('rig');
