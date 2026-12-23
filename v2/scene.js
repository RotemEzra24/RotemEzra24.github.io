// Scrub's recorded mission, replayed by scrolling. Room outline, lidar points, path and joint angles are the robot's own log;
// the opening view is the phone's position, solved from where Scrub was in the video vs on its map.
import * as THREE from 'three';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';

const $ = s => document.querySelector(s);
const sec = $('#run'), host = $('#stage'), video = $('#room');
const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
const clamp = (x, a = 0, b = 1) => Math.max(a, Math.min(b, x));
const ss = (a, b, x) => { x = clamp((x - a) / (b - a)); return x * x * (3 - 2 * x); };
const mix = (a, b, t) => a + (b - a) * t;

const INK = 0x0d151a, LINE = 0xe9f0f2, DIM = 0x5f7682, LIDAR = 0x48d1e2, SOCK = 0xff9540, BASKET = 0x5ed68a;
const D = Math.PI / 180;

// scroll position -> place in the recording (0..1)
let KNOTS;

async function start() {
  const V = new URL('.', import.meta.url);
  const [run, arm, bin] = await Promise.all([
    fetch(new URL('run.json', V)).then(r => r.json()), fetch(new URL('arm.json', V)).then(r => r.json()), fetch(new URL('arm.bin', V)).then(r => r.arrayBuffer())]);
  const gl = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' });
  gl.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
  gl.setClearColor(0, 0);
  const scene = new THREE.Scene(), cam = new THREE.PerspectiveCamera(40, 1, .02, 40);
  cam.up.set(0, 0, 1);

  // ---------- materials: dark solids that hide what is behind them, light edges
  const lines = [];
  const lm = (color, width = 1.2, opacity = 1) => { const m = new LineMaterial({ color, linewidth: width, transparent: true, opacity }); m.userData.o = opacity; lines.push(m); return m; };
  const fill = (color, opacity = 1) => new THREE.MeshBasicMaterial({ color, transparent: opacity < 1, opacity, polygonOffset: true, polygonOffsetFactor: 1.5, polygonOffsetUnits: 2, side: THREE.DoubleSide });
  const seg = (arr, mat) => { const g = new LineSegmentsGeometry(); g.setPositions(arr); const l = new LineSegments2(g, mat); l.frustumCulled = false; return l; };
  const M = { body: lm(LINE, 1.15), arm: lm(LINE, 1), soft: lm(0x9db0b9, 1), pcb: lm(BASKET, 1.1), lidar: lm(LIDAR, 1.4), wall: lm(LIDAR, 1.5, .95), wallSoft: lm(LIDAR, 1, .35), basket: lm(BASKET, 1.6), sock: lm(0xffd9b8, 1), path: lm(SOCK, 2.2) };
  const F = { body: fill(0x15212a), dark: fill(0x101a21), arm: fill(0x1a2831), sock: fill(SOCK), basket: fill(0x14272a), wall: fill(0x12222a, 1) };
  F.wall.transparent = true;
  // solids get a little shape from their own face direction, so the arm reads between its edges
  const shaped = (m, amount) => { m.onBeforeCompile = sh => { sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vP;').replace('#include <project_vertex>', '#include <project_vertex>\nvP = mvPosition.xyz;');
    sh.fragmentShader = sh.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vP;').replace('#include <opaque_fragment>', `vec3 nn = normalize(cross(dFdx(vP), dFdy(vP))); float li = max(0., dot(nn, normalize(vec3(-.45, .8, .5)))); outgoingLight *= 1. + ${amount.toFixed(2)} * li * li;\n#include <opaque_fragment>`); }; };
  shaped(F.arm, 2.6); shaped(F.body, .9); shaped(F.dark, .7); F.arm.polygonOffsetFactor = 2.5; F.arm.polygonOffsetUnits = 60;

  const solid = (p, geo, f, l, x = 0, y = 0, z = 0, angle = 25) => {
    geo.translate(x, y, z); p.add(new THREE.Mesh(geo, f));
    p.add(seg(new THREE.EdgesGeometry(geo, angle).attributes.position.array, l));
  };
  const box = (p, a, b, f = F.body, l = M.body) => solid(p, new THREE.BoxGeometry(b[0] - a[0], b[1] - a[1], b[2] - a[2]), f, l, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2);
  const cyl = (p, r, h, x, y, z, f = F.body, l = M.body, axis = 'z', n = 28) => { const g = new THREE.CylinderGeometry(r, r, h, n); if (axis === 'z') g.rotateX(Math.PI / 2); solid(p, g, f, l, x, y, z); };

  // ---------- Scrub (metres, x forward, z up, origin = turning centre on the floor)
  const robot = new THREE.Group(); scene.add(robot);
  const parts = Array.from({ length: 5 }, () => { const g = new THREE.Group(); robot.add(g); return g; });
  const [chassis, drive, brain, eyes, armG] = parts;
  for (const s of [1, -1]) {
    const L = .31, H = .066, r = H / 2, cx = -.025, y = s * .115, w = .046;
    const st = (l, h) => { const q = h / 2, sh = new THREE.Shape(); sh.moveTo(-l / 2 + q, -q); sh.lineTo(l / 2 - q, -q); sh.absarc(l / 2 - q, 0, q, -Math.PI / 2, Math.PI / 2, false); sh.lineTo(-l / 2 + q, q); sh.absarc(-l / 2 + q, 0, q, Math.PI / 2, Math.PI * 1.5, false); return sh; };
    const o = st(L, H); o.holes.push(st(L - .014, H - .014));
    const g = new THREE.ExtrudeGeometry(o, { depth: w, bevelEnabled: false, curveSegments: 14 }); g.rotateX(Math.PI / 2); g.translate(cx, y + w / 2, r);
    solid(chassis, g, F.dark, M.body, 0, 0, 0, 30);
    const c = []; const run = L - H, n = 21;                       // cleats
    for (let i = 0; i <= n; i++) { const x = cx - run / 2 + run * i / n; c.push(x, y - w / 2, H + .003, x, y + w / 2, H + .003, x, y - w / 2, H, x, y - w / 2, H + .003, x, y + w / 2, H, x, y + w / 2, H + .003); }
    for (const e of [1, -1]) for (let i = 1; i < 8; i++) { const a = -Math.PI / 2 + Math.PI * i / 8, x = cx + e * (run / 2 + Math.cos(a) * r), z = r + Math.sin(a) * r; c.push(x, y - w / 2, z, x, y + w / 2, z); }
    chassis.add(seg(c, M.soft));
    for (const [x, q] of [[-.122, .024], [-.075, .017], [-.025, .017], [.025, .017], [.072, .024]]) cyl(chassis, q, w * .8, x, y, q === .024 ? r : .024, F.body, M.soft, 'y', 20);
  }
  box(chassis, [-.165, -.088, .028], [.105, .088, .06], F.dark, M.body);
  for (const s of [1, -1]) cyl(chassis, .0125, .001, -.17, s * .04, .045, F.body, M.soft);
  box(drive, [-.165, -.024, .066], [-.03, .024, .092], F.body, M.body);                                    // battery
  box(drive, [-.02, -.042, .068], [.031, .042, .0705], F.dark, M.pcb);                                     // drive PCB
  box(drive, [-.012, -.014, .0785], [.016, .038, .081], F.dark, M.pcb); box(drive, [-.006, -.008, .081], [.01, .01, .0845], F.body, M.pcb);
  for (const y of [-.03, -.012, .006]) box(drive, [.022, y - .008, .0705], [.03, y + .008, .079], F.body, M.pcb);
  box(brain, [-.185, -.075, .1], [.045, .075, .104], F.body, M.body);
  for (const x of [-.17, -.02]) for (const y of [-.062, .062]) cyl(brain, .003, .036, x, y, .082, F.body, M.soft, 'z', 8);
  box(brain, [-.165, -.05, .112], [-.06, .05, .115], F.dark, M.pcb);
  box(brain, [-.15, -.034, .115], [-.08, .034, .121], F.body, M.body);
  for (let i = 0; i < 13; i++) { const y = -.032 + i * .064 / 12; box(brain, [-.15, y - .0008, .121], [-.08, y + .0008, .137], F.body, M.soft); }
  for (const y of [-.038, -.012, .014]) box(brain, [-.068, y - .0, .115], [-.054, y + .018, .13], F.body, M.soft);
  for (const x of [-.155, -.055]) for (const y of [-.045, .045]) cyl(eyes, .0028, .085, x, y, .158, F.body, M.soft, 'z', 8);
  box(eyes, [-.162, -.052, .2], [-.048, .052, .204], F.body, M.body);
  cyl(eyes, .0278, .02, -.103, 0, .214, F.dark, M.lidar, 'z', 40); cyl(eyes, .025, .021, -.103, 0, .2355, F.dark, M.lidar, 'z', 40);
  box(eyes, [.118, -.0125, .076], [.142, .0125, .101], F.dark, M.lidar);
  { const g = new THREE.CylinderGeometry(.0065, .0065, .012, 20); g.rotateZ(Math.PI / 2); solid(eyes, g, F.body, M.lidar, .148, 0, .0885); }

  // the arm: the official SO-101 CAD, moved by the recorded joint angles
  const links = {}, joints = {};
  for (const L of arm.links) {
    const g = new THREE.Group(); g.quaternion.set(L.quat[1], L.quat[2], L.quat[3], L.quat[0]); g.position.fromArray(L.pos);
    if (L.parent === 'world') { g.position.set(.10 - .0388, 0, .0974); armG.add(g); } else links[L.parent].add(g);
    const inner = new THREE.Group(); g.add(inner); links[L.name] = inner;
    if (L.joint) joints[L.joint] = { o: inner, a: new THREE.Vector3().fromArray(L.axis) };
    const f32 = (o, n) => { const s = new Int16Array(bin, o, n * 3), a = new Float32Array(n * 3); for (let i = 0; i < a.length; i++) a[i] = s[i] * 1e-5; return a; };
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(f32(...L.v), 3)); geo.setIndex(new THREE.BufferAttribute(new Uint16Array(bin, L.f[0], L.f[1] * 3), 1));
    inner.add(new THREE.Mesh(geo, F.arm)); inner.add(seg(f32(...L.e), M.arm));
  }
  const JN = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'];
  const tool = new THREE.Object3D(); tool.position.fromArray(run.tool); links.gripper.add(tool);

  // ---------- the room
  const room = new THREE.Group(); scene.add(room);
  const WH = .25, base = [], top = [];
  for (const w of run.walls) {
    const n = w.length, pos = [], idx = [];
    for (let i = 0; i < n; i++) { const [x, y] = w[i], [u, v] = w[(i + 1) % n]; base.push(x, y, 0, u, v, 0); top.push(x, y, WH, u, v, WH); if (i % 2 === 0) top.push(x, y, 0, x, y, WH); pos.push(x, y, 0, x, y, WH); const a = i * 2, b = ((i + 1) % n) * 2; idx.push(a, b, a + 1, b, b + 1, a + 1); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); room.add(new THREE.Mesh(g, F.wall));
  }
  room.add(seg(top, M.wallSoft)); const wallTop = []; for (let i = 0; i < top.length; i += 6) if (top[i + 2] === WH) wallTop.push(...top.slice(i, i + 6)); room.add(seg(wallTop, M.wall)); room.add(seg(base, M.wall));
  // herringbone floor, like the real one: planks 9 x 45 cm at 45 degrees to the walls
  const herring = new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: .5 });
  { const P = [], C = [], W = .09, n = 5, th = Math.atan2(.58, -.814) + Math.PI / 4, c = Math.cos(th), s = Math.sin(th), O = [-1.0, -.9], col = new THREE.Color(0x3a525e);
    const put = (x, y, u, v) => { for (const [a, b] of [[x, y], [u, v]]) { const X = O[0] + W * (c * a - s * b), Y = O[1] + W * (s * a + c * b), f = 1 - ss(1.0, 2.7, Math.hypot(X - O[0], Y - O[1])); P.push(X, Y, .001); C.push(col.r * f, col.g * f, col.b * f, f); } };
    for (let k = -34; k < 34; k++) for (let m = -5; m <= 5; m++) { const x = k + m * n, y = k - m * n; if (Math.hypot(x, y) > 32) continue; put(x, y, x + n, y); put(x, y, x, y + 1); put(x, y + 1, x, y + 1 + n); put(x, y + 1 + n, x + 1, y + 1 + n); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(P, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(C, 4)); room.add(new THREE.LineSegments(g, herring)); }
  // basket
  const bk = run.basket, bg = new THREE.Group(); const PHOTO = [bk.x + .04, bk.y + .138], DOCK = [bk.x - .07, bk.y + .05]; bg.rotation.z = bk.face; room.add(bg);
  { const d = .19, w = bk.width / 2, h = .24, k = .82, t = [[-d, -w], [d, -w], [d, w], [-d, w]], pos = [], idx = [], e = [];
    t.forEach(([x, y], i) => { const [u, v] = t[(i + 1) % 4]; pos.push(x * k, y * k, 0, x, y, h); const a = i * 2, b = (i + 1) % 4 * 2; idx.push(a, b, a + 1, b, b + 1, a + 1); e.push(x, y, h, u, v, h, x * .97, y * .97, h - .025, u * .97, v * .97, h - .025, x * k, y * k, 0, u * k, v * k, 0, x * k, y * k, 0, x, y, h);
      for (let q = 1; q < 6; q++) { const f = q / 6; const X = mix(x, u, f) * .93, Y = mix(y, v, f) * .93; e.push(X, Y, .1, X * 1.03, Y * 1.03, .19); } });
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); const m = new THREE.Mesh(g, F.basket); m.material.transparent = true; m.material.opacity = .72; m.material.depthWrite = false; bg.add(m); bg.add(seg(e, M.basket)); }
  // socks: rolled pairs
  const sockMeshes = run.socks.map((s, i) => {
    const g = new THREE.Group(), geo = new THREE.SphereGeometry(1, 18, 10); geo.rotateZ(Math.PI / 2); const p = geo.attributes.position;
    for (let k = 0; k < p.count; k++) { const x = p.getX(k), y = p.getY(k), z = p.getZ(k), b = 1 + .09 * Math.sin(5 * x + i * 2) + .06 * Math.sin(7 * y + 3 * z); p.setXYZ(k, x * .058, y * .034 * b, z * .03 * b); }
    g.add(new THREE.Mesh(geo, F.sock)); const e = []; for (let r = 1; r < 9; r++) for (let q = 0; q < 24; q++) { const X = -.9 + r * .2, R = Math.sqrt(Math.max(0, 1 - X * X)), a = q / 24 * 2 * Math.PI, b = (q + 1) / 24 * 2 * Math.PI, f = t => { const y = R * Math.cos(t), z = R * Math.sin(t), l = 1.03 + .09 * Math.sin(5 * X + i * 2) + .06 * Math.sin(7 * y + 3 * z); return [X * .058, y * .034 * l, z * .03 * l]; }; e.push(...f(a), ...f(b)); }
    g.add(seg(e, M.sock)); g.rotation.z = [2.2, .6, 1.4, 2.8, .9][i % 5]; scene.add(g); return g;
  });
  // lidar points + the path driven so far
  const NP = Math.max(...run.scans.map(s => s.length / 2)), ptG = new THREE.BufferGeometry(); ptG.setAttribute('position', new THREE.BufferAttribute(new Float32Array(NP * 3), 3));
  const ptM = new THREE.PointsMaterial({ color: 0xbdf5fd, size: 4, sizeAttenuation: false, transparent: true, opacity: .95 }); const pts = new THREE.Points(ptG, ptM); pts.frustumCulled = false; scene.add(pts);
  const N = run.n, pose = i => [run.pose[i * 3] / 1000, run.pose[i * 3 + 1] / 1000, run.pose[i * 3 + 2] / 1000];
  const pathA = []; let lp = pose(0); const pathI = [0];
  for (let i = 1; i < N; i++) { const p = pose(i); if (Math.hypot(p[0] - lp[0], p[1] - lp[1]) > .012) { pathA.push(lp[0], lp[1], .004, p[0], p[1], .004); pathI.push(i); lp = p; } }
  const path = seg(pathA, M.path); scene.add(path);

  // ---------- state at a place in the recording
  const at = w => { let a = 0, b = N - 1; while (b - a > 1) { const m = (a + b) >> 1; run.w[m] / 10000 <= w ? a = m : b = m; } const d = run.w[b] - run.w[a]; return a + clamp(d > 0 ? (w * 10000 - run.w[a]) / d : 0); };
  const POSE = (w) => { const f = at(w), i = Math.floor(f), k = f - i, j = Math.min(i + 1, N - 1), a = pose(i), b = pose(j); return { f, x: mix(a[0], b[0], k), y: mix(a[1], b[1], k), th: mix(a[2], b[2], k), j: JN.map((_, q) => mix(run.joints[i * 6 + q], run.joints[j * 6 + q], k) / 1000) }; };
  const SHOW = [0, -10 * D, 23.5 * D, 77.8 * D, 0, .6];
  const tmp = new THREE.Vector3(), q = new THREE.Quaternion(), inB = new THREE.Vector3();
  function setState(w, show, lift) {
    const p = POSE(w); robot.position.set(p.x, p.y, 0); robot.rotation.z = p.th;
    JN.forEach((n, i) => { const J = joints[n]; if (J) J.o.quaternion.setFromAxisAngle(J.a, mix(p.j[i], SHOW[i], show)); });
    const e = [0, .055, .13, .225, 0];                                     // exploded view
    parts.forEach((g, i) => g.position.set(i === 4 ? .17 * lift : 0, 0, (i === 4 ? .1 : e[i]) * lift));
    robot.updateMatrixWorld(true);
    run.socks.forEach((s, i) => {
      const m = sockMeshes[i], held = w >= s.hold && w < s.drop, gone = w >= s.drop;
      if (held) { tool.getWorldPosition(tmp); const k = ss(s.hold, s.hold + .012, w); m.position.set(mix(s.at[0], tmp.x, k), mix(s.at[1], tmp.y, k), Math.max(.028, tmp.z - .008)); }
      else if (gone) { const k = ss(s.drop, s.drop + .008, w); inB.set((i % 2 - .5) * .1, (i - 2) * .085, .05 + (i % 2) * .02).applyAxisAngle(tmp.set(0, 0, 1), bk.face); m.position.set(bk.x + inB.x, bk.y + inB.y, mix(.3, inB.z, k * k)); }
      else m.position.set(s.at[0], s.at[1], .029);
    });
    const sc = run.scans[clamp(Math.round(p.f / run.fps), 0, run.scans.length - 1)], a = ptG.attributes.position; for (let i = 0; i < NP; i++) { const k = i * 2 < sc.length; a.setXYZ(i, k ? sc[i * 2] : 0, k ? sc[i * 2 + 1] : 0, k ? WH : -9); } a.needsUpdate = true;
    let c = 0; while (c < pathI.length && pathI[c] < p.f) c++; path.geometry.instanceCount = Math.max(0, c - 1); path.visible = c > 1;
    return p;
  }

  // ---------- cameras
  const pv = new THREE.Vector3(), C = run.cam, m4 = new THREE.Matrix4().makeBasis(new THREE.Vector3(...C.R[0]), new THREE.Vector3(...C.R[1]).negate(), new THREE.Vector3(...C.R[2]).negate());
  const phone = { p: new THREE.Vector3(...C.C), q: new THREE.Quaternion().setFromRotationMatrix(m4) };
  const look = (px, py, pz, tx, ty, tz) => { const p = new THREE.Vector3(px, py, pz), m = new THREE.Matrix4().lookAt(p, new THREE.Vector3(tx, ty, tz), new THREE.Vector3(0, 0, 1)); return { p, t: new THREE.Vector3(tx, ty, tz), q: new THREE.Quaternion().setFromRotationMatrix(m) }; };
  const rel = (r, a, b, h, ta, tb, th) => { const c = Math.cos(r.th), s = Math.sin(r.th), f = (u, v) => [r.x + c * u - s * v, r.y + s * u + c * v]; return look(...f(a, b), h, ...f(ta, tb), th); };
  let W = 1, H = 1, port = false;
  const wide = k => port ? k * 1.85 : k;
  const roomy = k => port ? k * 2.7 : k;
  const VIEWS = [   // from this scroll position on: camera, field of view, sideways shift of the picture (share of the width)
    { s: 0, v: () => phone, fov: 0, dx: 0 },                             // up: how far the picture sits above the middle on a phone (share of the height); the strip under the page header stays free (--clear)
    { s: .27, v: () => look(-.05, 1.0, roomy(1.95), -.95, -.95, 0), fov: 46, dx: .1, up: .07 },
    { s: .36, v: r => rel(r, -.8 * wide(1), .42, .52, .32, 0, .06), fov: 40, dx: .1, up: .07 },
    { s: .46, v: r => rel(r, .82 * wide(1), -.98 * wide(1), .5, .17, 0, .13), fov: 34, dx: .14, up: .07 },
    { s: .585, v: r => rel(r, -.35, .95 * wide(1), .62, .28, 0, .13), fov: 40, dx: .12, up: .06 },
    { s: .685, v: () => look(.1, 1.0, roomy(2.35), -1.05, -.95, 0), fov: 46, dx: .06, up: .07 },
    { s: .845, v: r => rel(r, .95 * wide(1), -1.2 * wide(1), .62, .06, 0, .27), fov: 32, dx: 0 },
    { s: 1.01, v: r => rel(r, 1.3 * wide(1), -.8 * wide(1), .6, .06, 0, .27), fov: 32, dx: 0 }];
  const HOLD = [.13, .035, .04, .085, .035, .1, .04, 0];                    // how long a view stays before moving on
  // the phone's picture: the video box, filled like object-fit: cover
  const photo = () => { const w = video.offsetWidth, h = video.offsetHeight, k = Math.max(w / C.w, h / C.h), [px, py] = getComputedStyle(video).objectPosition.split(' ').map(v => parseFloat(v) / 100); return { k, x: video.offsetLeft + (w - C.w * k) * px + C.w * k / 2, y: video.offsetTop + (h - C.h * k) * py + C.h * k / 2 }; };
  let ph = { k: 1, x: 0, y: 0 };
  const phoneFov = () => 2 * Math.atan(H / 2 / (C.f * ph.k)) / D;
  function setCam(s, r) {
    let i = 0; while (i < VIEWS.length - 2 && s >= VIEWS[i + 1].s) i++;
    const a = VIEWS[i], b = VIEWS[i + 1], k = ss(a.s + HOLD[i], b.s, s), A = a.v(r), B = b.v(r);
    if (!A.t) { cam.position.lerpVectors(A.p, B.p, k); cam.quaternion.slerpQuaternions(A.q, B.q, k); }
    else {                                                                 // circle around what we look at, never through it
      const t = pv.lerpVectors(A.t, B.t, k), ax = A.p.x - A.t.x, ay = A.p.y - A.t.y, bx = B.p.x - B.t.x, by = B.p.y - B.t.y, a0 = Math.atan2(ay, ax); let da = Math.atan2(by, bx) - a0; da = Math.atan2(Math.sin(da), Math.cos(da));
      const an = a0 + da * k, ra = mix(Math.hypot(ax, ay), Math.hypot(bx, by), k); cam.position.set(t.x + ra * Math.cos(an), t.y + ra * Math.sin(an), mix(A.p.z, B.p.z, k)); cam.lookAt(t);
    }
    const fa = a.fov || phoneFov(), fb = b.fov || phoneFov(); cam.fov = 2 * Math.atan(mix(Math.tan(fa * D / 2), Math.tan(fb * D / 2), k)) / D;
    const px = ph.x / W - .5, py = .5 - ph.y / H, dx = mix(i ? (port ? 0 : a.dx) : px, port ? 0 : b.dx, k), dy = mix(i ? (port ? a.up ?? .12 : 0) : py, port ? b.up ?? .12 : 0, k);
    cam.setViewOffset(W, H, -dx * W, dy * H, W, H);
  }

  // ---------- captions and labels in the page
  const caps = [...sec.querySelectorAll('.cap')].map(e => ({ e, a: +e.dataset.a, b: +e.dataset.b }));
  const tags = run.socks.map((_, i) => { const e = document.createElement('div'); e.className = 'tag'; e.innerHTML = `<i></i><b>sock ${i + 1}</b>`; host.appendChild(e); return e; });
  const partEls = [...sec.querySelectorAll('.part')], anchors = [[.02, -.14, .035], [.012, -.04, .07], [-.17, -.06, .115], [-.103, -.028, .235], null], count = [...document.querySelectorAll('#count i')];
  const svg = $('#leaders');
  const screen = v => { pv.copy(v).project(cam); return [(pv.x + 1) / 2 * W, (1 - pv.y) / 2 * H, pv.z < 1]; };
  const show = (e, o) => { e.style.opacity = o; e.style.visibility = o > .01 ? 'visible' : 'hidden'; };

  function frame(s) {
    const w = KNOTS(s), ex = ss(.83, .92, s), r = setState(w, ss(.79, .85, s), ex);
    setCam(s, r); cam.updateMatrixWorld(); cam.updateProjectionMatrix();
    const draw = ss(.055, .13, s), dark = ss(.15, .25, s), out = 1 - ss(.78, .84, s);
    video.style.transform = `scale(${1 + .07 * (1 - ss(0, .055, s))})`; video.style.opacity = 1 - dark; $('#shade').style.opacity = 1 - dark;
    M.wall.opacity = .95 * draw * out; M.wallSoft.opacity = .4 * draw * out; F.wall.opacity = dark * out * .94; F.wall.depthWrite = dark > .5; herring.opacity = .75 * dark * mix(1, out, .75); ptM.opacity = .9 * draw * out;
    room.children.forEach(o => { if (o.material === F.wall) o.visible = F.wall.opacity > .01; }); pts.visible = ptM.opacity > .01;
    bg.position.set(mix(PHOTO[0], DOCK[0], dark), mix(PHOTO[1], DOCK[1], dark), 0);   // over the picture: where the phone sees it; in the replay: where Scrub measured it when docked
    M.basket.opacity = draw * out; F.basket.opacity = .72 * dark * out; bg.visible = draw * out > .01;
    robot.visible = dark > .02; const rf = dark; for (const m of [M.body, M.arm, M.soft, M.pcb, M.lidar]) m.opacity = rf; for (const f of [F.body, F.dark, F.arm]) { f.transparent = rf < 1; f.opacity = rf; }
    sockMeshes.forEach(m => m.visible = dark > .02 && out > .02); F.sock.transparent = dark * out < 1; F.sock.opacity = dark * out; M.sock.opacity = dark * out;
    M.path.opacity = dark * out * .9; path.visible = path.visible && M.path.opacity > .01;
    // sock brackets: from the moment Scrub had each one on its map
    run.socks.forEach((k, i) => { const on = ss(k.found, k.found + .004, w) * (w < k.hold - .012 ? 1 : 0) * ss(.13, .15, s) * out * Math.max(1 - ss(.35, .37, s), ss(.685, .7, s)); const p = screen(sockMeshes[i].position); show(tags[i], p[2] ? on : 0); tags[i].classList.toggle('flip', p[0] > W - 115); tags[i].style.transform = `translate(${p[0].toFixed(1)}px,${p[1].toFixed(1)}px)`; });
    caps.forEach(c => { const o = c.a <= 0 ? 1 - ss(c.b - .03, c.b, s) : ss(c.a, c.a + .02, s) * (1 - ss(c.b - .02, c.b, s)); show(c.e, o); c.e.style.setProperty('--y', `${(1 - ss(c.a, c.a + .03, s)) * (c.a > 0 ? 26 : 0) - ss(c.b - .03, c.b, s) * 26}px`); });
    show($('#count'), ss(.25, .28, s) * out); count.forEach((e, i) => e.classList.toggle('in', w >= run.socks[i].drop + .006));
    // part names with leader lines
    let L = '';
    partEls.forEach((e, i) => { const o = ss(.875 + i * .014, .9 + i * .014, s); show(e, o); if (port || o < .01) return;
      if (i === 4) links.upper_arm.getWorldPosition(tmp); else tmp.set(...anchors[i]).applyMatrix4(parts[i].matrixWorld);
      const p = screen(tmp), left = e.classList.contains('l'), b = e.getBoundingClientRect(), h = host.getBoundingClientRect(), x = left ? b.right - h.left + 14 : b.left - h.left - 14, y = b.top - h.top + 14, mx = left ? Math.min(p[0] - 30, x + 60) : Math.max(p[0] + 30, x - 60);
      L += `<path d="M${x} ${y}H${mx}L${p[0]} ${p[1]}" opacity="${o}"/><circle cx="${p[0]}" cy="${p[1]}" r="3.5" opacity="${o}"/>`; });
    svg.innerHTML = L;
    gl.render(scene, cam);
  }
  const ch = run.ch, K = [[0, 0], [.13, 0], [.22, .0135], [.3, ch.drive], [.43, ch.try], [.565, ch.carry], [.645, ch.drop - .002], [.69, ch.again], [.80, 1], [1, 1]];
  KNOTS = s => { let i = 0; while (i < K.length - 2 && s >= K[i + 1][0]) i++; return mix(K[i][1], K[i + 1][1], clamp((s - K[i][0]) / (K[i + 1][0] - K[i][0]))); };

  let cur = -1, raf = 0;
  // four socks in the repeat part: it gets more of the page than its share
  const X0 = .69, X1 = .80, EXTRA = .16;
  const target = () => { const u = clamp((scrollY - sec.offsetTop) / Math.max(1, sec.offsetHeight - innerHeight)) / (1 - EXTRA), e = EXTRA / (1 - EXTRA), r = X1 - X0 + e; return clamp(u < X0 ? u : u < X0 + r ? X0 + (u - X0) / r * (X1 - X0) : u - e); };
  let last = 0;                                                            // eased by time, not by frame: a slow phone keeps up with the finger
  function tick(now) { raf = 0; const t = target(), dt = Math.min(250, Math.max(8, now - last || 16)); last = now; if (sec.getBoundingClientRect().bottom < -50 && cur === t) return; cur = cur < 0 || reduce ? t : cur + (t - cur) * (1 - Math.exp(-dt / 95)); if (Math.abs(t - cur) < .00004) cur = t; frame(cur); if (cur !== t) kick(); }
  const kick = () => { if (!raf) raf = requestAnimationFrame(tick); };
  function size() { W = host.clientWidth; H = host.clientHeight; port = W / H < .85; ph = photo(); gl.setSize(W, H, false); cam.aspect = W / H; lines.forEach(m => m.resolution.set(W, H)); cur = -1; kick(); }
  gl.domElement.setAttribute('aria-hidden', 'true'); host.insertBefore(gl.domElement, host.querySelector('#leaders'));
  addEventListener('scroll', kick, { passive: true }); new ResizeObserver(size).observe(host); size();
  document.documentElement.classList.add('scene-on');
  window.__scene = { frame, at: () => cur, info: gl.info };
}
start().catch(e => { document.documentElement.classList.add('scene-off'); console.warn('3D scene unavailable', e); });
