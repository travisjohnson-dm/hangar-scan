// Plays back one finished run: true robot motion, sensor sweeps, measured points.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const $ = (id) => document.getElementById(id);
const COLOUR = { ground: 0x4a9bf0, crane: 0xf2793d, tracker: 0x62c7a0 };
const css = (kind) => `var(--${kind})`;
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const renderer = new THREE.WebGLRenderer({ canvas: $('view'), antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x11151a);
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentRotation.x = Math.PI / 2;
scene.environmentIntensity = 0.55;
const sun = new THREE.DirectionalLight(0xffffff, 1.7);
sun.position.set(25, -30, 60);
sun.castShadow = true;
sun.shadow.mapSize.set(4096, 4096);
Object.assign(sun.shadow.camera, { left: -55, right: 55, top: 55, bottom: -55, near: 5, far: 130 });
sun.shadow.bias = -0.0005;
sun.shadow.normalBias = 0.05;
scene.add(sun);
const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 600);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.maxDistance = 220;

const gltf = new GLTFLoader(), stl = new STLLoader();
const models = {};
async function model(name) {
  models[name] ??= gltf.loadAsync(`models/${name}.glb`).then((g) => {
    g.scene.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    return g.scene;
  });
  return (await models[name]).clone(true);
}

let run = null; // everything belonging to the run on screen
let time = 0, playing = false, following = null, dirty = true;
const layers = { points: true, object: true, hangar: true, fov: true, paths: true, reflectors: true };

// --- small helpers -----------------------------------------------------------
const clock = (t) => {
  const s = Math.floor(t), h = Math.floor(s / 3600), m = Math.floor(s / 60) % 60;
  return (h ? `${h}:${String(m).padStart(2, '0')}` : `${m}`) + `:${String(s % 60).padStart(2, '0')}`;
};
function before(rows, t, get = (r) => r[0]) { // index of the last row at or before t
  let a = 0, b = rows.length - 1;
  while (a < b) { const m = (a + b + 1) >> 1; if (get(rows[m]) <= t) a = m; else b = m - 1; }
  return a;
}
function sample(track, t) {
  if (!track.length) return [];
  const i = before(track, t), p = track[i], q = track[Math.min(i + 1, track.length - 1)];
  const f = q[0] > p[0] ? Math.min(Math.max((t - p[0]) / (q[0] - p[0]), 0), 1) : 0;
  return p.slice(1).map((v, k) => v + (q[k + 1] - v) * f);
}
const matrix = (rows) => new THREE.Matrix4().set(...rows.flat());
function element(tag, text, cls) {
  const e = document.createElement(tag);
  if (text !== undefined) e.textContent = text;
  if (cls) e.className = cls;
  return e;
}
const nameOf = (id) => id.replace(/^spot_/, 'Spot ').replace(/^crane_1$/, 'Crane scanner').replace(/^tracker_1$/, 'Laser tracker');

// --- the scanner's view ------------------------------------------------------
// The mirror sweeps a full vertical circle less the blind cone below, while the head
// turns half a circle. The fan is drawn at the working range, the outline around it.
function makeView(kind, spec) {
  const group = new THREE.Group(), R = spec.range_m, blind = THREE.MathUtils.degToRad(spec.blind_deg), colour = COLOUR[kind];
  const shape = [0, 0, 0], index = [], steps = 72, start = -Math.PI / 2 + blind, sweep = 2 * Math.PI - 2 * blind;
  for (let i = 0; i <= steps; i++) { const a = start + sweep * i / steps; shape.push(Math.cos(a) * R, 0, Math.sin(a) * R); }
  for (let i = 1; i <= steps; i++) index.push(0, i, i + 1);
  const fan = new THREE.BufferGeometry();
  fan.setAttribute('position', new THREE.Float32BufferAttribute(shape, 3));
  fan.setIndex(index);
  const sheet = new THREE.Mesh(fan, new THREE.MeshBasicMaterial({ color: colour, transparent: true, opacity: 0.2, side: THREE.DoubleSide, depthWrite: false }));
  const rim = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute([...shape, 0, 0, 0], 3)),
    new THREE.LineBasicMaterial({ color: colour, transparent: true, opacity: 0.9 }));
  const turning = new THREE.Group();
  turning.add(sheet, rim);
  const lines = [], r = R * Math.sin(blind), z = -R * Math.cos(blind), n = 64;
  for (let i = 0; i < n; i++) {
    const a = 2 * Math.PI * i / n, b = 2 * Math.PI * (i + 1) / n;
    lines.push(r * Math.cos(a), r * Math.sin(a), z, r * Math.cos(b), r * Math.sin(b), z, R * Math.cos(a), R * Math.sin(a), 0, R * Math.cos(b), R * Math.sin(b), 0);
    if (i % 8 === 0) {
      lines.push(0, 0, 0, r * Math.cos(a), r * Math.sin(a), z);
      for (let k = 0; k < 20; k++) {
        const e = (j) => -Math.PI / 2 + blind + (Math.PI - blind) * j / 20, p = e(k), q = e(k + 1);
        lines.push(R * Math.cos(p) * Math.cos(a), R * Math.cos(p) * Math.sin(a), R * Math.sin(p), R * Math.cos(q) * Math.cos(a), R * Math.cos(q) * Math.sin(a), R * Math.sin(q));
      }
    }
  }
  const outline = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(lines, 3)),
    new THREE.LineBasicMaterial({ color: colour, transparent: true, opacity: 0.16 }));
  group.add(turning, outline);
  return { group, turning, outline };
}

// --- robots ------------------------------------------------------------------
const THIGH = 0.321, SHIN = 0.34, BODY = 0.46;
function walk(spot, x, y, yaw, travelled, moving, heading) {
  // Trot: diagonal feet swing together. Foot height and reach follow distance walked.
  spot.position.z = BODY + (moving ? 0.006 * Math.sin(travelled / 0.28 * 2 * Math.PI) : 0);
  for (const [k, leg] of ['fl', 'fr', 'hl', 'hr'].entries()) {
    const side = leg[1] === 'l' ? 1 : -1, phase = (travelled / 0.56 + (k === 0 || k === 3 ? 0 : 0.5)) % 1;
    let reach = 0, lift = 0;
    if (moving) {
      if (phase < 0.5) reach = 0.14 * (1 - 4 * phase);
      else { const s = (phase - 0.5) * 2; reach = -0.14 * Math.cos(Math.PI * s); lift = 0.075 * Math.sin(Math.PI * s); }
    }
    const dx = reach * Math.cos(heading), dy = reach * Math.sin(heading), down = spot.position.z - 0.036 - lift;
    const hip = side * 0.1108, across = hip + dy, reachDown = Math.sqrt(Math.max(across ** 2 + down ** 2 - hip ** 2, 0.01));
    const hx = Math.atan2(across, down) - Math.atan2(hip, reachDown);
    const d = Math.min(Math.hypot(dx, reachDown), THIGH + SHIN - 0.004);
    const bend = Math.acos((THIGH ** 2 + SHIN ** 2 - d ** 2) / (2 * THIGH * SHIN)), knee = Math.PI - bend;
    const lean = Math.atan2(-dx, reachDown) + Math.acos((THIGH ** 2 + d ** 2 - SHIN ** 2) / (2 * THIGH * d));
    spot.legs[leg].hx.rotation.x = hx;
    spot.legs[leg].hy.rotation.y = lean + 0.078; // the knee sits 25 mm ahead of the thigh line
    spot.legs[leg].kn.rotation.y = -knee - 0.078;
  }
}

async function makeRobot(r, spec) {
  const out = { ...r, root: new THREE.Group(), scanner: null, travelled: [] };
  const base = matrix(r.base);
  out.basePosition = new THREE.Vector3().setFromMatrixPosition(base);
  if (r.kind === 'tracker') {
    const t = await model('tracker');
    base.decompose(out.root.position, out.root.quaternion, out.root.scale);
    out.root.add(t);
    out.head = t.getObjectByName('head');
    out.optics = t.getObjectByName('optics');
    out.beam = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3)),
      new THREE.LineBasicMaterial({ color: 0xff4040 }));
    out.beam.frustumCulled = false;
    return out;
  }
  if (r.kind === 'ground') {
    const spot = await model('spot');
    out.body = spot.getObjectByName('body');
    out.body.legs = Object.fromEntries(['fl', 'fr', 'hl', 'hr'].map((l) => [l, Object.fromEntries(['hx', 'hy', 'kn'].map((j) => [j, spot.getObjectByName(`${l}_${j}`)]))]));
    out.root.add(spot, await model('spot_payload'));
  } else {
    out.root.add(await model('scan_head'));
    const cable = new THREE.CylinderGeometry(0.009, 0.009, 1, 8).rotateX(Math.PI / 2).translate(0, 0, 0.5);
    out.cables = [-0.05, 0.05].map((x) => {
      const c = new THREE.Mesh(cable, new THREE.MeshStandardMaterial({ color: 0x555b63, metalness: 0.8, roughness: 0.4 }));
      c.position.set(x, 0, 0.36);
      out.root.add(c);
      return c;
    });
  }
  let total = 0;
  r.track.forEach((q, i) => { if (i) total += Math.hypot(q[1] - r.track[i - 1][1], q[2] - r.track[i - 1][2]); out.travelled.push(total); });
  const mount = new THREE.Group();
  matrix(r.sensors[0].offset).decompose(mount.position, mount.quaternion, mount.scale);
  out.scanner = await model('scanner');
  out.scanHead = out.scanner.getObjectByName('head');
  out.mirror = out.scanner.getObjectByName('mirror');
  out.view = makeView(r.kind, spec);
  mount.add(out.scanner, out.view.group);
  out.root.add(mount);
  out.targets = {};
  for (const t of r.reflectors) {
    const ball = await model('reflector'), ring = new THREE.Mesh(new THREE.TorusGeometry(0.06, 0.004, 8, 32), new THREE.MeshBasicMaterial({ color: COLOUR.tracker }));
    ball.position.set(...t.at);
    ring.name = 'ring';
    ball.add(ring);
    out.root.add(ball);
    out.targets[t.id] = ball;
  }
  // Route: the part already covered and the rest of the current leg.
  const line = new Float32Array(r.track.length * 3);
  r.track.forEach((q, i) => { const p = place(out, q.slice(1)); line.set([p.x, p.y, r.kind === 'ground' ? 0.04 : p.z], 3 * i); });
  const geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(line, 3));
  out.trail = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: COLOUR[r.kind], transparent: true, opacity: 0.75 }));
  out.ahead = new THREE.Line(geometry.clone(), new THREE.LineBasicMaterial({ color: 0xffffff }));
  out.trail.frustumCulled = out.ahead.frustumCulled = false;
  return out;
}
function place(r, q) {
  return new THREE.Vector3(r.basePosition.x + q[0], r.basePosition.y + q[1], r.basePosition.z + (r.kind === 'crane' ? q[2] : 0));
}

// --- loading a run -----------------------------------------------------------
const POINTS = {
  vertexShader: `attribute vec3 facing; uniform vec3 low, extent; uniform float size, pixels; varying float light;
    void main() { vec4 p = viewMatrix * vec4(low + position * extent, 1.0); gl_Position = projectionMatrix * p;
      vec3 n = normalize(facing); light = 0.34 + 0.46 * max(dot(n, normalize(vec3(0.35, -0.45, 0.8))), 0.0) + 0.24 * max(dot(n, normalize(cameraPosition - (low + position * extent))), 0.0);
      gl_PointSize = clamp(size * pixels / -p.z, 1.0, 9.0); }`,
  fragmentShader: `uniform vec3 colour; varying float light; void main() { gl_FragColor = vec4(colour * light, 1.0);
      #include <colorspace_fragment>
    }`,
};

const fetched = new Map(); // models of the object and hangar, which don't change during a run
async function load(entry, keep = null) {
  if (!keep) {
    $('loading').hidden = false;
    $('loading').textContent = `Loading ${entry.label ?? entry.id}`;
    playing = false;
  }
  const get = async (f, opts) => { const r = await fetch(entry.base + f, opts); if (!r.ok) throw new Error(`${f} is missing`); return r; };
  const once = (f) => { const url = entry.base + f; if (!fetched.has(url)) fetched.set(url, get(f).then((r) => r.arrayBuffer()).catch((e) => { fetched.delete(url); throw e; })); return fetched.get(url); };
  const data = keep?.data ?? await get('scene.json', { cache: 'no-store' }).then((r) => r.json());
  const [buffer, objectBytes, hangarBytes] = await Promise.all([get(data.points_file ?? 'points.bin').then((r) => r.arrayBuffer()), once('object.stl'), once('hangar.stl')]);
  const next = { data, entry, group: new THREE.Group(), scans: [] };
  const { group } = next;

  const hangar = new THREE.Group(), room = stl.parse(hangarBytes);
  const roomMesh = new THREE.Mesh(room, new THREE.MeshStandardMaterial({ color: 0x3d4650, roughness: 0.95, metalness: 0, side: THREE.FrontSide, envMapIntensity: 0.5 }));
  roomMesh.receiveShadow = true;
  hangar.add(roomMesh);
  next.hangar = hangar;
  if (data.crane_parts) {
    next.bridge = await model('crane_bridge');
    next.trolley = await model('crane_trolley');
    hangar.add(next.bridge, next.trolley);
    for (const m of [next.bridge, next.trolley]) m.traverse((o) => { o.castShadow = false; });
  }
  const shape = stl.parse(objectBytes);
  next.object = new THREE.Mesh(shape, new THREE.MeshStandardMaterial({ color: 0x2b333d, roughness: 0.85, metalness: 0, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: 2, polygonOffsetUnits: 4 }));
  next.object.castShadow = next.object.receiveShadow = true;
  group.add(hangar, next.object);

  next.robots = await Promise.all(data.robots.map((r) => makeRobot(r, data.scanner)));
  for (const r of next.robots) group.add(r.root, ...[r.trail, r.ahead, r.beam].filter(Boolean));

  const n = data.points.count, positions = new Uint16Array(buffer, 0, 3 * n), normals = new Int8Array(buffer, 6 * n, 3 * n);
  next.cloud = new THREE.Group();
  const area = data.robots.length && n ? Math.sqrt(surface(shape) / n) : 0.05;
  data.scans.forEach((s, i) => {
    const kind = data.robots.find((r) => r.id === s.robot).kind;
    if (s.count) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(positions.slice(3 * s.first, 3 * (s.first + s.count)), 3, true));
      g.setAttribute('facing', new THREE.BufferAttribute(normals.slice(3 * s.first, 3 * (s.first + s.count)), 3, true));
      const m = new THREE.ShaderMaterial({ ...POINTS, uniforms: { low: { value: new THREE.Vector3(...data.points.low) }, extent: { value: new THREE.Vector3(...data.points.size) },
        size: { value: area * 1.9 }, pixels: { value: 1 }, colour: { value: new THREE.Color(COLOUR[kind]) } } });
      const p = new THREE.Points(g, m);
      p.frustumCulled = false;
      next.cloud.add(p);
      next.scans.push({ ...s, i, points: p });
    }
  });
  group.add(next.cloud);
  next.marks = new THREE.Group();
  for (const c of data.collisions) {
    const m = new THREE.Mesh(new THREE.TorusGeometry(0.5, 0.05, 10, 40), new THREE.MeshBasicMaterial({ color: 0xff3b3b, depthTest: false }));
    m.position.set(...c.position);
    m.userData.t = c.t;
    next.marks.add(m);
  }
  group.add(next.marks);

  if (run) { scene.remove(run.group); run.group.traverse((o) => { if (o.isPoints || o === run.object) { o.geometry.dispose(); o.material.dispose(); } }); }
  run = next;
  scene.add(group);
  describe();
  if (keep) {
    time = Math.min(keep.atEdge ? data.duration : keep.time, data.duration);
    following = null;
    update();
    const r = keep.following && run.robots.find((o) => o.id === keep.following);
    if (r) { run.group.updateMatrixWorld(true); r.last = r.root.getWorldPosition(new THREE.Vector3()); following = r; }
    setPlaying(keep.playing);
  } else {
    time = 0;
    following = null;
    look('Overview');
    resize();
    update();
  }
  $('golive').hidden = !data.live;
  $('loading').hidden = true;
}
function surface(g) {
  const p = g.attributes.position, a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
  let sum = 0;
  for (let i = 0; i < p.count; i += 3) { a.fromBufferAttribute(p, i); b.fromBufferAttribute(p, i + 1).sub(a); c.fromBufferAttribute(p, i + 2).sub(a); sum += b.cross(c).length() / 2; }
  return sum;
}

// --- drawing one moment ------------------------------------------------------
const activityAt = (r, t) => { const i = before(r.activity, t, (a) => a.t0), a = r.activity[i]; return a && a.t0 <= t && t < a.t1 ? a : null; };
const spotPoint = new THREE.Vector3(), tmp = new THREE.Vector3(), turn = new THREE.Quaternion();

function update() {
  const { data } = run;
  let shown = 0;
  for (const s of run.scans) {
    const f = Math.min(Math.max((time - s.t0) / (s.t1 - s.t0), 0), 1), k = Math.floor(f * s.count);
    s.points.geometry.setDrawRange(0, k);
    s.points.visible = k > 0;
    shown += k;
  }
  run.shown = data.points.count ? shown / data.points.count : 0;
  for (const r of run.robots) {
    const now = activityAt(r, time);
    r.now = now;
    if (r.kind === 'tracker') continue;
    const q = sample(r.track, time), at = place(r, q), i = before(r.track, time), step = r.track[i + 1];
    r.root.position.copy(at);
    if (r.kind === 'ground') {
      r.root.rotation.z = q[2];
      const moving = now && now.kind !== 'capture' && now.kind !== 'charge' && step && Math.hypot(step[1] - r.track[i][1], step[2] - r.track[i][2]) > 0.004;
      const part = step ? Math.hypot(q[0] - r.track[i][1], q[1] - r.track[i][2]) : 0;
      walk(r.body, ...q, r.travelled[i] + part, moving, moving ? Math.atan2(step[2] - r.track[i][2], step[1] - r.track[i][1]) - q[2] : 0);
    } else {
      const top = 22.75 - at.z - 0.36;
      for (const c of r.cables) c.scale.z = Math.max(top, 0.1);
      if (run.bridge) { run.bridge.position.x = at.x + 12; run.trolley.position.set(at.x + 12, at.y - 6, 0); }
    }
    const scanning = now?.kind === 'capture', f = scanning ? Math.min(Math.max((time - data.scans[now.scan].t0) / (now.t1 - data.scans[now.scan].t0), 0), 1) : 0;
    r.scanHead.rotation.z = f * Math.PI + Math.PI / 2;
    if (scanning) r.mirror.rotation.x = time * 40;
    r.view.group.visible = layers.fov;
    r.view.turning.visible = scanning;
    r.view.turning.rotation.z = f * Math.PI;
    r.view.outline.material.opacity = scanning ? 0.22 : 0.06;
    r.trail.visible = r.ahead.visible = layers.paths;
    r.trail.geometry.setDrawRange(0, i + 1);
    const last = now && !scanning ? before(r.track, now.t1) : i;
    r.ahead.geometry.setDrawRange(i, Math.max(last - i + 1, 0));
    for (const b of Object.values(r.targets)) b.getObjectByName('ring').visible = layers.reflectors;
  }
  run.group.updateMatrixWorld(true);
  for (const r of run.robots) {
    if (r.kind !== 'tracker') continue;
    const owner = r.now && run.robots.find((o) => o.targets?.[r.now.target]);
    r.beam.visible = Boolean(owner) && layers.reflectors;
    if (owner) {
      owner.targets[r.now.target].getWorldPosition(spotPoint);
      const p = r.beam.geometry.attributes.position, from = r.root.position;
      p.setXYZ(0, from.x, from.y, from.z); p.setXYZ(1, spotPoint.x, spotPoint.y, spotPoint.z); p.needsUpdate = true;
      tmp.copy(spotPoint).sub(from);
      r.head.rotation.z = Math.atan2(tmp.y, tmp.x);
      r.optics.rotation.y = -Math.atan2(tmp.z, Math.hypot(tmp.x, tmp.y));
    }
  }
  run.cloud.visible = layers.points;
  run.object.visible = layers.object;
  run.hangar.visible = layers.hangar;
  let alert = null;
  for (const m of run.marks.children) { m.visible = m.userData.t <= time; m.quaternion.copy(camera.quaternion); }
  for (const c of data.collisions) if (c.t <= time && time < c.t + Math.max(4, +$('speed').value * 2)) alert = c;
  $('alert').hidden = !alert;
  if (alert) $('alert').textContent = `Collision at ${clock(alert.t)}: ${nameOf(alert.robot)} (${alert.link}) touched ${alert.other} ${alert.other_link ?? ''}`;
  panels();
  dirty = true;
}

// --- panels ------------------------------------------------------------------
const doing = (r) => {
  const a = r.now;
  if (!a) return r.activity.length && time > r.activity.at(-1).t1 ? 'Finished' : r.kind === 'tracker' ? 'Waiting' : 'Planning';
  if (a.kind === 'capture') return { search: 'Search scan', medium: 'Scanning', fine: 'Fine scan' }[a.mode];
  if (a.kind === 'track') return `Measuring ${nameOf(a.target.replace(/_refl_.*/, ''))}`;
  if (a.kind === 'charge') return 'Charging';
  return r.kind === 'crane' ? 'Moving' : 'Walking';
};
function positionCheck(report) { // the same rule as runner/run.py, for runs made before it
  const c = report.tracker_check, n = Math.max(report.stations ?? 0, 1);
  if (!c || c.stations < 0.25 * n) return { status: 'Unverified', reason: `the tracker could check only ${c?.stations ?? 0} of ${n} stations` };
  if (c.suspects.length) return { status: 'Degraded', reason: `the tracker disagreed by over 3 mm at ${c.suspects.length} of the ${c.stations} stations it checked, so parts of the cloud may be shifted` };
  return { status: 'Verified', reason: `the tracker agreed within ${c.worst_mm.toFixed(1)} mm at all ${c.stations} stations it checked` };
}
function describe() {
  const { data, entry } = run, { report } = data, score = report.score, rows = [];
  if (score) {
    const limit = 3 * report.draft;
    rows.push([`Coverage at ${limit} mm`, `${(100 * score.coverage_3mm).toFixed(1)}%`], ['Coverage at 100 mm', `${(100 * score.coverage_100mm).toFixed(1)}%`], ['RMS error', `${(1000 * score.rms_m).toFixed(2)} mm`]);
  }
  if (data.live) rows.push(['Known surface scanned', `${(100 * report.estimated_done).toFixed(1)}%`]);
  const check = report.check ?? positionCheck(report);
  if (!data.live) rows.push(['Position check', check.status]);
  rows.push([data.live ? 'Simulated so far' : 'Time to full scan', clock(report.scan_time_s)], ['Collisions', data.collisions.length], ['Sensors', `${report.sensors} of 20`], [data.live ? 'Points shown' : 'Points', `${(report.points / 1e6).toFixed(report.points < 1e7 ? 1 : 0)}M`]);
  $('result').replaceChildren(...rows.flatMap(([a, b]) => [element('dt', a), element('dd', b)]));
  $('note').textContent = data.live ? 'Live: this scan is running now and the view updates by itself. You can also close the page: this browser keeps the run in its Run list, and this page\'s address opens it anywhere. Its PLY is ready to download there when it finishes.'
    : [report.draft > 1 ? `Coarse test run: points are ${report.draft} times further apart than in a full run.` : '',
      `Position check: ${check.reason}.`].filter(Boolean).join(' ');
  $('cloud').hidden = !entry.cloud;
  if (entry.cloud) $('cloud').href = entry.cloud;
  $('robots').replaceChildren(...run.robots.map((r) => {
    const b = element('button', undefined, 'robot');
    b.style.setProperty('--c', css(r.kind));
    b.title = `Follow ${nameOf(r.id)}`;
    r.ui = { state: element('span', '', 'wide'), battery: element('span') };
    b.append(element('b', nameOf(r.id)), r.ui.battery, element('span', [...new Set([r.kind === 'crane' ? 'Hangar crane' : r.product.replace(/ on the .*/, ''), ...(r.kind === 'tracker' ? [] : r.sensors.map((s) => s.product))])].join(' + '), 'wide'), r.ui.state);
    b.onclick = () => follow(r);
    return b;
  }));
  run.log = [...data.scans.filter((s) => s.ok).map((s) => ({ t: s.t1, text: `${nameOf(s.robot)}: ${s.mode === 'search' ? 'search' : s.mode} scan done` })),
    ...data.collisions.map((c) => ({ t: c.t, bad: true, text: `Collision: ${nameOf(c.robot)} (${c.link}) and ${c.other}` })),
    ...data.robots.flatMap((r) => r.activity.filter((a) => a.kind === 'charge').map((a) => ({ t: a.t0, text: `${nameOf(r.id)}: charging` }))),
    ...(data.live ? [] : [{ t: report.scan_time_s, text: 'Scan complete' }])].sort((a, b) => a.t - b.t);
  run.logged = -1;
  $('seek').max = data.duration;
}
function panels() {
  $('clock').textContent = `${clock(time)} / ${clock(run.data.duration)}${run.data.live ? ' so far' : ''}`;
  $('share').textContent = `${(100 * run.shown).toFixed(0)}% of points in`;
  $('seek').value = time;
  $('seek').setAttribute('aria-valuetext', clock(time));
  for (const r of run.robots) {
    const s = doing(r), b = r.battery.length ? `${Math.round(100 * r.battery[before(r.battery, time)][1])}%` : '';
    if (r.ui.state.textContent !== s) r.ui.state.textContent = s;
    if (r.ui.battery.textContent !== b) r.ui.battery.textContent = b;
  }
  let k = 0;
  while (k < run.log.length && run.log[k].t <= time) k++;
  if (k !== run.logged) {
    run.logged = k;
    $('events').replaceChildren(...run.log.slice(Math.max(0, k - 12), k).reverse().map((e) => { const li = element('li', undefined, e.bad ? 'collision' : ''); li.append(element('span', clock(e.t)), element('span', e.text)); return li; }));
  }
  timeline();
}
function timeline() {
  const c = $('timeline'), w = c.clientWidth, h = c.clientHeight, d = Math.min(devicePixelRatio, 2);
  if (!w) return;
  if (c.width !== Math.round(w * d)) { c.width = w * d; c.height = h * d; run.strip = null; }
  const g = c.getContext('2d');
  if (!run.strip) { // scans per robot, share of points over time, collisions
    run.strip = new OffscreenCanvas(c.width, c.height);
    const s = run.strip.getContext('2d'), T = run.data.duration, x = (t) => t / T * w, style = getComputedStyle(document.documentElement);
    s.scale(d, d);
    const movers = run.robots.filter((r) => r.kind !== 'tracker'), lane = 20 / movers.length;
    movers.forEach((r, i) => {
      for (const a of r.activity) if (a.kind === 'capture') {
        s.globalAlpha = a.mode === 'search' ? 0.4 : 1;
        s.fillStyle = style.getPropertyValue(`--${r.kind}`);
        s.fillRect(x(a.t0), h - 20 + i * lane, Math.max(x(a.t1) - x(a.t0) - 1, 1), Math.max(lane - 1.5, 1));
      }
    });
    s.globalAlpha = 1;
    s.beginPath(); s.moveTo(0, h - 24);
    for (let i = 0; i <= w; i += 2) {
      const t = i / w * T, share = run.scans.reduce((sum, q) => sum + q.count * Math.min(Math.max((t - q.t0) / (q.t1 - q.t0), 0), 1), 0) / (run.data.points.count || 1);
      s.lineTo(i, h - 24 - share * (h - 28));
    }
    s.strokeStyle = '#c6d0db'; s.lineWidth = 1.5; s.stroke();
    s.lineTo(w, h - 24); s.closePath(); s.fillStyle = 'rgba(198,208,219,.12)'; s.fill();
    s.fillStyle = style.getPropertyValue('--bad');
    for (const k of run.data.collisions) s.fillRect(x(k.t) - 1.5, 0, 3, h);
  }
  g.clearRect(0, 0, c.width, c.height);
  g.drawImage(run.strip, 0, 0);
  g.fillStyle = '#fff';
  g.fillRect(time / run.data.duration * c.width - d, 0, 2 * d, c.height);
}

// --- camera ------------------------------------------------------------------
function look(name) {
  const [low, high] = run.data.box.map((b) => new THREE.Vector3(...b)), middle = low.clone().add(high).multiplyScalar(0.5);
  const size = Math.max(high.distanceTo(low), 3);
  const views = {
    Overview: [new THREE.Vector3(62, -66, 46), new THREE.Vector3(0, 0, 3)],
    Object: [middle.clone().add(new THREE.Vector3(0.5, -0.62, 0.36).multiplyScalar(size)), middle],
    Below: [new THREE.Vector3(Math.min(Math.max(middle.x + size * 0.28, -37), 37), Math.min(Math.max(middle.y - size * 0.32, -31), 31), 0.6), middle],
    Top: [new THREE.Vector3(0, -0.1, 112), new THREE.Vector3()],
  };
  following = null;
  camera.position.copy(views[name][0]);
  controls.target.copy(views[name][1]);
  if (name === 'Object') { // as close as still shows all of it between the panels
    const way = views[name][0].clone().sub(middle).normalize(), room = innerWidth > 900 ? 0.6 : 0.9;
    for (let d = size * 0.4; d < size * 4; d *= 1.06) {
      camera.position.copy(middle).addScaledVector(way, d);
      camera.lookAt(middle);
      camera.updateMatrixWorld();
      const fits = [0, 1, 2, 3, 4, 5, 6, 7].every((k) => {
        tmp.set(k & 1 ? high.x : low.x, k & 2 ? high.y : low.y, k & 4 ? high.z : low.z).project(camera);
        return Math.abs(tmp.x) < room && Math.abs(tmp.y) < 0.68 && tmp.z < 1;
      });
      if (fits) break;
    }
  }
  dirty = true;
}
function follow(r) {
  following = r;
  run.group.updateMatrixWorld(true);
  const p = r.root.getWorldPosition(new THREE.Vector3()), far = { ground: 4.5, crane: 9, tracker: 3.2 }[r.kind];
  following.last = p.clone();
  controls.target.copy(p).z += r.kind === 'ground' ? 0.5 : 0;
  camera.position.copy(controls.target).add(new THREE.Vector3(0.75, r.kind === 'tracker' ? 0.8 : -0.8, 0.35).multiplyScalar(far));
  dirty = true;
}

function resize() {
  const w = innerWidth, h = innerHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.fov = w < h ? 60 : 42;
  camera.updateProjectionMatrix();
  if (run) {
    const pixels = h * renderer.getPixelRatio() / (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)));
    for (const s of run.scans) s.points.material.uniforms.pixels.value = pixels;
    timeline();
  }
  dirty = true;
}
addEventListener('resize', resize);
controls.addEventListener('change', () => { dirty = true; });

let last = performance.now();
renderer.setAnimationLoop((now) => {
  const dt = Math.min((now - last) / 1000, 0.1);
  last = now;
  if (run && playing) {
    time = Math.min(time + dt * +$('speed').value, run.data.duration);
    if (time >= run.data.duration && !run.data.live) setPlaying(false); // a live run waits here for more
    update();
  }
  if (following) {
    const p = following.root.getWorldPosition(tmp);
    if (!p.equals(following.last)) { const move = p.clone().sub(following.last); camera.position.add(move); controls.target.add(move); following.last.copy(p); }
  }
  controls.update();
  if (dirty && run) { renderer.render(scene, camera); dirty = false; }
});

// --- controls ----------------------------------------------------------------
function setPlaying(on) {
  if (on && run && time >= run.data.duration && !run.data.live) time = 0;
  playing = on;
  $('play').textContent = on ? 'Pause' : 'Play';
  $('play').setAttribute('aria-label', on ? 'Pause' : 'Play');
}
$('play').onclick = () => setPlaying(!playing);
$('golive').onclick = () => { if (run) { time = run.data.duration; update(); setPlaying(true); } };
$('seek').oninput = (e) => { time = +e.target.value; if (run) update(); };
addEventListener('keydown', (e) => {
  if (e.code === 'Space' && !/INPUT|SELECT|BUTTON|A/.test(document.activeElement.tagName) && !$('dialog').open) { e.preventDefault(); setPlaying(!playing); }
});
for (const [key, label] of Object.entries({ points: 'Measured points', object: 'Object surface (not yet scanned)', hangar: 'Hangar', fov: 'Sensor field of view', paths: 'Paths', reflectors: 'Reflectors and tracker beam' })) {
  const l = element('label'), box = element('input');
  box.type = 'checkbox'; box.checked = layers[key];
  box.onchange = () => { layers[key] = box.checked; if (run) update(); };
  l.append(box, label);
  $('layers').append(l);
}
for (const name of ['Overview', 'Object', 'Below', 'Top']) { const b = element('button', name); b.onclick = () => run && look(name); $('cameras').append(b); }

// --- runs and uploads --------------------------------------------------------
let runs = [], live = false;
// Uploads are private: the shared list holds only sample runs, and each browser
// remembers its own runs. A run's link (the address with #id) opens it anywhere.
const MINE = 'hangar-scan-runs';
const mine = () => { try { return JSON.parse(localStorage.getItem(MINE)) ?? []; } catch { return []; } };
const remember = (id) => { try { localStorage.setItem(MINE, JSON.stringify([id, ...mine().filter((x) => x !== id)].slice(0, 50))); } catch { /* private mode */ } };
async function listRuns() {
  const api = () => fetch('/api/runs', { cache: 'no-store', signal: AbortSignal.timeout(15000) }).catch(() => null);
  let reply = await api();
  if (!reply?.ok) { await new Promise((r) => setTimeout(r, 2000)); reply = await api(); } // once more, e.g. during a deploy
  live = Boolean(reply?.ok && reply.headers.get('content-type')?.includes('json'));
  if (!live) reply = await fetch('runs.json');
  let found = await reply.json();
  if (live) {
    const wanted = [...new Set([...mine(), ...(location.hash ? [decodeURIComponent(location.hash.slice(1))] : [])])].filter((id) => !found.some((r) => r.id === id));
    const own = await Promise.all(wanted.map((id) => fetch(`/api/runs/${encodeURIComponent(id)}`, { cache: 'no-store', signal: AbortSignal.timeout(15000) }).then((r) => (r.ok ? r.json() : null)).catch(() => null)));
    found = [...own.filter(Boolean).map((r) => ({ ...r, own: mine().includes(r.id) })), ...found];
  }
  runs = found.filter((r) => ['done', 'running', 'waiting'].includes(r.state) || !live);
  $('upload').hidden = !live;
  $('runs').replaceChildren(...runs.map((r) => { const o = element('option', (r.label ?? r.id) + (r.state === 'done' ? '' : ' (scanning now)') + (r.own ? ' (yours)' : '')); o.value = r.id; return o; }));
}
let opening = 0; // which open() is current, so an older live loop stops
async function open(id) {
  const entry = runs.find((r) => r.id === id) ?? runs[0];
  const mine = ++opening;
  if (!entry) { $('loading').textContent = 'No runs yet. Choose "Scan a new object" to start one.'; return; }
  $('runs').value = entry.id;
  history.replaceState(null, '', `#${encodeURIComponent(entry.id)}`);
  if (entry.state !== 'done') return watchLive(entry, mine);
  try { await load(entry); } catch (e) { console.error(e); $('loading').hidden = false; $('loading').textContent = `This run could not be opened: ${e.message}`; }
}
// Live mode: show the run as it happens. New snapshots arrive about every 30 s of
// computing; the speed control fast-forwards up to the latest moment, then waits there.
async function watchLive(entry, mine) {
  $('cloud').hidden = $('golive').hidden = true; // nothing to download until it finishes
  $('loading').hidden = false;
  $('loading').textContent = `Starting ${entry.label ?? entry.id}. The robots appear here within a minute or so.`;
  let shown = null, first = true;
  while (mine === opening) {
    const s = await fetch(`/api/runs/${encodeURIComponent(entry.id)}`, { cache: 'no-store' }).then((r) => r.json()).catch(() => null);
    if (mine !== opening) return;
    if (s) progressBox(entry.id, s);
    if (s?.state === 'done') {
      const keep = run && run.entry.id === entry.id ? { time, playing, following: following?.id, atEdge: time >= run.data.duration - 1 } : null;
      await listRuns();
      const done = runs.find((r) => r.id === entry.id);
      if (mine !== opening || !done) return;
      $('runs').value = done.id;
      try { await load(done, keep && { ...keep, atEdge: false }); } catch (e) { console.error(e); }
      return;
    }
    if (s?.state === 'failed') { $('loading').hidden = false; $('loading').textContent = `The run failed. ${s.error ?? ''}`; return; }
    if (s?.base) {
      const data = await fetch(s.base + 'scene.json', { cache: 'no-store' }).then((r) => (r.ok ? r.json() : null)).catch(() => null);
      if (mine !== opening) return;
      if (data && data.snapshot !== shown) {
        const keep = first ? { data, time: 0, playing: true, atEdge: false } : { data, time, playing, following: following?.id, atEdge: time >= run.data.duration - 1 };
        try {
          await load({ ...s, ...entry, base: s.base }, keep);
          if (first) { look('Overview'); resize(); update(); first = false; }
          shown = data.snapshot;
        } catch (e) { console.error(e); }
      }
    }
    await new Promise((r) => setTimeout(r, 5000));
  }
}
function progressBox(id, s) {
  $('job').hidden = s.state === 'done';
  $('jobname').textContent = id;
  $('jobtext').textContent = s.state === 'waiting' ? 'Waiting for the current run to finish'
    : s.state === 'failed' ? `The run failed. ${s.error ?? ''}`
    : s.scans ? `${s.scans} scans, ${clock(s.sim_time)} simulated, ${s.surface}% of the surface found so far is scanned` : 'Starting the robots';
  if (s.surface) $('jobbar').value = s.surface; else $('jobbar').removeAttribute('value');
}
$('runs').onchange = (e) => open(e.target.value);
addEventListener('hashchange', async () => { const id = decodeURIComponent(location.hash.slice(1)); if (id && id !== $('runs').value) { await listRuns(); open(id); } });

let chosen = null;
function choose(file) {
  chosen = file ?? null;
  const ok = chosen && /\.stl$/i.test(chosen.name);
  $('filename').textContent = chosen ? `${chosen.name}, ${(chosen.size / 1e6).toFixed(1)} MB` : 'Drop an STL here or choose a file';
  $('problem').textContent = chosen && !ok ? 'Choose a file that ends in .stl.' : '';
  $('start').disabled = !ok;
}
$('upload').onclick = () => { choose(null); $('file').value = ''; $('dialog').showModal(); };
$('file').onchange = (e) => choose(e.target.files[0]);
for (const type of ['dragover', 'dragleave', 'drop']) $('drop').addEventListener(type, (e) => {
  e.preventDefault();
  $('drop').classList.toggle('over', type === 'dragover');
  if (type === 'drop') choose(e.dataTransfer.files[0]);
});
$('start').onclick = async (e) => {
  e.preventDefault();
  $('start').disabled = true;
  $('problem').textContent = '';
  try {
    const query = new URLSearchParams({ name: chosen.name, fleet: $('fleet').value });
    const reply = await fetch(`/api/runs?${query}`, { method: 'POST', body: chosen, headers: { 'X-Requested-With': 'viewer' } });
    const body = await reply.json();
    if (!reply.ok) throw new Error(body.error);
    $('dialog').close();
    remember(body.id);
    await listRuns();
    open(body.id);
  } catch (error) { $('problem').textContent = error.message; $('start').disabled = false; }
};

window.viewer = { seek(t) { time = Math.min(Math.max(t, 0), run.data.duration); update(); }, follow: (id) => follow(run.robots.find((r) => r.id === id)), look, get run() { return run; }, camera, controls, setPlaying };
await listRuns();
await open(decodeURIComponent(location.hash.slice(1)));
