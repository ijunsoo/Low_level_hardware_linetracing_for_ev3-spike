// =====================================================================
//  3D view of a simulator run (ES module, Three.js). It replays the pose the simulator computed
//  (sim/core.py trace rows, as web/worker.js streams them to web/app.js); it runs no physics of its own.
//
//  Page setup: an import map before any module script (three pinned to 0.170.0):
//    <script type="importmap">{"imports": {
//      "three": "https://cdn.jsdelivr.net/npm/three@0.170.0/build/three.module.js",
//      "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/"}}</script>
//  then  const { createView3D } = await import("./view3d.js");   (works from a classic script such as app.js)
//
//  API
//    const v3 = createView3D(container, opts)     the canvas fills `container` (give it a size, e.g. aspect-ratio)
//      opts.assets   folder with robots.json and the robot meshes (default "assets3d/", relative to the page)
//      opts.model    "auto" (default): the LDraw mesh whose wheel track, wheel and sensor distance are closest to
//                    the run's robot (EV3 profiles and robots no mesh fits get a simple robot built from the
//                    robot's own numbers); "simple"; or a mesh name from robots.json
//      opts.camera   "chase" (default) | "top" | "orbit" (mouse: orbit drags/zooms; chase zooms with the wheel once
//                    the view was clicked)
//      opts.sensors  show the simulator's sensor spots under the robot (default true)
//      opts.trail    show the path driven so far (default true)
//    v3.setTrack(t)        t = app.js trackImg {canvas, x0, y0, res, w, h, start, end, heading, obstacles}, or the
//                          worker's track image {w, h, x0, y0, res, data | rle, start, end, heading, obstacles}.
//                          The same object again does nothing.
//    v3.setRobot(geom, profile)  robot shape before a run: app.js robotGeom() / the worker's "robot" message
//                          {sensors: [[fwd, left] mm], axle, wheel, body?, white, black}; profile = name (optional)
//    v3.setRun(frames, meta)  frames = Float32Array, rows of meta.cols values: t s, x mm, y mm, lat mm, dutyL %,
//                          dutyR %, heading rad (counter-clockwise from +x), sensor raws...; x, y = middle of the
//                          drive axle, world y up. meta = {cols, robot: the worker's "robot" message, profile?}.
//                          The same arrays again do nothing; a longer array (streaming) updates; setRun(null) clears.
//    v3.seek(t)            show the pose at t seconds (app.js: call it from its tick with playT)
//    v3.time(), v3.duration()
//    v3.play(), v3.pause(), v3.playing(), v3.setSpeed(x)   the view's own clock (standalone use, test page)
//    v3.onTime = (t) => {}  called while the own clock runs
//    v3.setCamera(mode, {follow})  "chase" | "top" | "orbit"; orbit follows the robot unless follow is false
//    v3.setModel(name)     as opts.model
//    v3.info()             {model, wheelTrack, ...} what is shown
//    v3.resize()           also automatic (ResizeObserver)
//    v3.render()           draw now (screenshots); v3.three = {THREE, scene, camera, renderer, controls, robot} for debugging
//    v3.dispose()
//    v3.ready              Promise: robots.json read (and the first mesh loaded, when one fits)
//
//  World: millimetres, x right, y up on the mat (as the 2D view), z up from the mat. Meshes from
//  web/tools/make_robot_mesh.py are in the robot frame: x forward, y left, z up, origin = drive-axle middle
//  on the floor, so the mesh sits at (x, y) rotated by the heading.
// =====================================================================
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";

const DEFAULTS = { assets: "assets3d/", model: "auto", camera: "chase", sensors: true, trail: true };
const MAT = "#f6f6f2", LINE = "#1c1e23", TABLE = 0xb99a74, TRAIL = 0x2f6fdf;
const CREASE = Math.cos(THREE.MathUtils.degToRad(38));
const meshCache = new Map();               // url -> Promise<decoded mesh>

// ---------------------------------------------------------------- robot mesh (web/tools/make_robot_mesh.py)
function planes32(u8, off, n, k) {
  // k uint32 streams of n values, each stored as 4 byte planes (low byte first)
  const out = [];
  for (let s = 0; s < k; s++) {
    const a = new Uint32Array(n), b = off + s * 4 * n;
    for (let i = 0; i < n; i++) a[i] = (u8[b + i] | (u8[b + n + i] << 8) | (u8[b + 2 * n + i] << 16) | (u8[b + 3 * n + i] << 24)) >>> 0;
    out.push(a);
  }
  return out;
}

function creasedGeometry(pos, idx) {
  // Indexed welded triangles -> non-indexed geometry with normals averaged over the faces around a vertex that
  // are within the crease angle (smooth cylinders, sharp box edges). Winding does not matter (double-sided).
  const m = idx.length / 3, nv = pos.length / 3;
  const fn = new Float32Array(m * 3), fu = new Float32Array(m * 3);
  for (let f = 0; f < m; f++) {
    const a = idx[3 * f] * 3, b = idx[3 * f + 1] * 3, c = idx[3 * f + 2] * 3;
    const ux = pos[b] - pos[a], uy = pos[b + 1] - pos[a + 1], uz = pos[b + 2] - pos[a + 2];
    const vx = pos[c] - pos[a], vy = pos[c + 1] - pos[a + 1], vz = pos[c + 2] - pos[a + 2];
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const l = Math.hypot(nx, ny, nz) || 1;
    fn[3 * f] = nx; fn[3 * f + 1] = ny; fn[3 * f + 2] = nz;
    fu[3 * f] = nx / l; fu[3 * f + 1] = ny / l; fu[3 * f + 2] = nz / l;
  }
  const deg = new Uint32Array(nv + 1);
  for (let i = 0; i < idx.length; i++) deg[idx[i] + 1]++;
  for (let v = 0; v < nv; v++) deg[v + 1] += deg[v];
  const fill = deg.slice(0, nv), adj = new Uint32Array(idx.length);
  for (let i = 0; i < idx.length; i++) adj[fill[idx[i]]++] = (i / 3) | 0;
  const P = new Float32Array(m * 9), N = new Float32Array(m * 9);
  for (let f = 0; f < m; f++) {
    const x = fu[3 * f], y = fu[3 * f + 1], z = fu[3 * f + 2];
    for (let k = 0; k < 3; k++) {
      const v = idx[3 * f + k], o = 9 * f + 3 * k;
      P[o] = pos[3 * v]; P[o + 1] = pos[3 * v + 1]; P[o + 2] = pos[3 * v + 2];
      let sx = 0, sy = 0, sz = 0;
      for (let j = deg[v]; j < deg[v + 1]; j++) {
        const g = adj[j];
        if (x * fu[3 * g] + y * fu[3 * g + 1] + z * fu[3 * g + 2] > CREASE) { sx += fn[3 * g]; sy += fn[3 * g + 1]; sz += fn[3 * g + 2]; }
      }
      const l = Math.hypot(sx, sy, sz);
      if (l > 0) { N[o] = sx / l; N[o + 1] = sy / l; N[o + 2] = sz / l; } else { N[o] = x; N[o + 1] = y; N[o + 2] = z; }
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(P, 3));
  g.setAttribute("normal", new THREE.BufferAttribute(N, 3));
  g.computeBoundingSphere();
  return g;
}

async function fetchBytes(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(url + ": HTTP " + r.status);
  let u8 = new Uint8Array(await r.arrayBuffer());
  if (u8[0] === 0x1f && u8[1] === 0x8b) {          // gzip (a server that already decoded it sends plain bytes)
    if (typeof DecompressionStream === "undefined") throw new Error("this browser cannot unpack gzip");
    u8 = new Uint8Array(await new Response(new Blob([u8]).stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer());
  }
  return u8;
}

function loadMesh(url) {
  if (meshCache.has(url)) return meshCache.get(url);
  const p = (async () => {
    const r = await fetch(url);
    if (!r.ok) throw new Error(url + ": HTTP " + r.status);
    const man = await r.json();
    const u8 = await fetchBytes(new URL(man.bin, new URL(url, location.href)).href);
    const q = man.quant_mm;
    const groups = man.groups.map((gr) => {
      const n = gr.pos[1], m = gr.idx[1];
      const [ax, ay, az] = planes32(u8, gr.pos[0], n, 3);
      const pos = new Float32Array(n * 3);
      [ax, ay, az].forEach((a, c) => {
        let v = 0;
        for (let i = 0; i < n; i++) { const z = a[i]; v += (z >>> 1) ^ -(z & 1); pos[3 * i + c] = v * q; }
      });
      const [da, db, dc] = planes32(u8, gr.idx[0], m, 3);
      const idx = new Uint32Array(m * 3);
      let i0 = 0;
      for (let k = 0; k < m; k++) { i0 += da[k]; idx[3 * k] = i0; idx[3 * k + 1] = i0 + db[k]; idx[3 * k + 2] = i0 + dc[k]; }
      return { spinner: gr.spinner, rgb: gr.rgb, alpha: gr.alpha, material: gr.material, geometry: creasedGeometry(pos, idx) };
    });
    return { manifest: man, groups };
  })();
  meshCache.set(url, p);
  p.catch(() => meshCache.delete(url));
  return p;
}

const matCache = new Map();
function plastic(rgb, alpha = 1, kind = "") {
  const key = rgb + alpha + kind;
  if (!matCache.has(key)) {
    matCache.set(key, new THREE.MeshStandardMaterial({
      color: new THREE.Color(rgb), roughness: kind === "rubber" ? 0.88 : (kind === "metal" ? 0.35 : 0.42),
      metalness: kind === "metal" ? 0.6 : 0.0, side: THREE.DoubleSide, transparent: alpha < 1, opacity: alpha,
    }));
  }
  return matCache.get(key);
}

function meshRobot(mesh) {
  // -> {group, spinners: [{pivot, source, scale}], wheelTrack, dims}
  const group = new THREE.Group(), spinners = [];
  const pivots = mesh.manifest.spinners.map((s) => {
    const pivot = new THREE.Group();
    pivot.position.set(s.centre[0], s.centre[1], s.centre[2]);
    group.add(pivot);
    spinners.push({ pivot, source: s.source, scale: s.scale });
    return pivot;
  });
  for (const g of mesh.groups) {
    const m = new THREE.Mesh(g.geometry, plastic(g.rgb, g.alpha, g.material));
    m.castShadow = true; m.receiveShadow = true;
    (g.spinner >= 0 ? pivots[g.spinner] : group).add(m);
  }
  const d = mesh.manifest.dims;
  return { group, spinners, wheelTrack: d.wheel_track_mm, dims: d, name: mesh.manifest.name || mesh.manifest.source };
}

// ---------------------------------------------------------------- simple robot from the profile's numbers
function simpleRobot(geom, ev3) {
  const group = new THREE.Group(), spinners = [];
  const R = (+geom.wheel || 56) / 2, half = (+geom.axle || 112) / 2;
  const sens = (geom.sensors || [[90, 0]]).map((s) => [+s[0], +s[1]]);
  const sx = Math.max(...sens.map((s) => s[0])), sxMin = Math.min(...sens.map((s) => s[0]));
  const sy0 = Math.min(...sens.map((s) => s[1])), sy1 = Math.max(...sens.map((s) => s[1]));
  const box = (w, d, h, x, y, z, rgb, kind) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), plastic(rgb, 1, kind));
    m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; group.add(m); return m;
  };
  const brick = ev3 ? ["#6C6E68", "#FFFFFF"] : ["#FFFFFF", "#F2CD37"];
  const body = geom.body && geom.body.length === 3 ? geom.body.map(Number) : null;
  const back = body ? body[1] : Math.max(50, Math.min(70, half * 0.6));
  const hubW = Math.min(2 * half - 46, ev3 ? 110 : 88), hubL = ev3 ? 110 : 88;
  box(hubL, Math.max(40, hubW), ev3 ? 40 : 32, -back + hubL / 2, 0, R + 22, brick[0]);                  // hub / brick
  box(hubL * 0.5, Math.max(30, hubW) * 0.4, 2, -back + hubL / 2, 0, R + 22 + (ev3 ? 21 : 17), brick[1]); // its top panel
  for (const s of [1, -1]) {                                                                              // motors
    const mo = new THREE.Mesh(new THREE.CylinderGeometry(15, 15, Math.max(20, half - hubW / 2 - 14), 20), plastic(ev3 ? "#A0A5A9" : "#3EC2DD"));
    mo.position.set(0, s * (hubW / 2 + Math.max(20, half - hubW / 2 - 14) / 2 + 2), R); mo.castShadow = true; group.add(mo);
  }
  const frontEnd = Math.max(sx, 40);
  box(frontEnd + 10, 16, 8, frontEnd / 2 - 5, 0, R - 4, "#A0A5A9");                                  // sensor arm
  box(16, sy1 - sy0 + 24, 8, sx, (sy0 + sy1) / 2, 34, "#A0A5A9");                                    // sensor bar
  for (const [x, y] of sens) {
    box(16, 16, 22, x, y, 18, ev3 ? "#FFFFFF" : "#FFFFFF");
    box(10, 10, 2, x, y, 6, "#05131D");
  }
  if (sxMin > 60) {                                                                                       // front support ball
    const ball = new THREE.Mesh(new THREE.SphereGeometry(9, 20, 14), plastic("#A0A5A9", 1, "metal"));
    ball.position.set(Math.min(sxMin - 30, frontEnd), 0, 9); ball.castShadow = true; group.add(ball);
    box(14, 14, R - 14, ball.position.x, 0, 14 + (R - 14) / 2, "#6C6E68");
  }
  for (const [s, side] of [[1, "L"], [-1, "R"]]) {                                                        // wheels
    const pivot = new THREE.Group();
    pivot.position.set(0, s * half, R);
    const tyre = new THREE.Mesh(new THREE.CylinderGeometry(R, R, 14, 36), plastic("#1B2A34", 1, "rubber"));
    const rim = new THREE.Mesh(new THREE.CylinderGeometry(R * 0.62, R * 0.62, 15, 24), plastic("#A0A5A9"));
    for (const m of [tyre, rim]) { m.castShadow = true; pivot.add(m); }
    for (let k = 0; k < 3; k++) {                                                                       // spokes show the rotation
      const sp = new THREE.Mesh(new THREE.BoxGeometry(R * 1.1, 16, 4), plastic("#6C6E68"));
      sp.rotation.y = (k * Math.PI) / 3; pivot.add(sp);
    }
    group.add(pivot);
    spinners.push({ pivot, source: side, scale: 1 / R });
  }
  return { group, spinners, wheelTrack: 2 * half, dims: null, name: "simple" };
}

// ---------------------------------------------------------------- track (the mat)
function rleToBytes(rle, n) {
  const out = new Uint8Array(n);
  let p = 0, v = 0;
  for (const run of rle) { if (v) out.fill(1, p, Math.min(n, p + run)); p += run; v ^= 1; }
  return out;
}

function lineMask(t) {
  // Line coverage 0..1 per raster pixel (row 0 = lowest y), from app.js trackImg.canvas or the worker's image
  const n = t.w * t.h, m = new Float32Array(n);
  if (t.canvas) {
    const a = t.canvas.getContext("2d").getImageData(0, 0, t.w, t.h).data;
    for (let i = 0; i < n; i++) m[i] = a[4 * i + 3] / 255;
  } else {
    const d = t.data ? (t.data instanceof Uint8Array ? t.data : new Uint8Array(t.data)) : rleToBytes(t.rle || [], n);
    for (let i = 0; i < n; i++) m[i] = d[i] ? 1 : 0;
  }
  return m;
}

function blurMask(m, w, h) {
  // separable Gaussian, sigma 1 pixel: the 0.5 contour of the blurred, bilinearly scaled mask is a smooth edge
  // in the same place as the raster's edge (straight edges keep the simulator's line width)
  const k = [0.054, 0.242, 0.408, 0.242, 0.054], tmp = new Float32Array(m.length), out = new Float32Array(m.length);
  for (let y = 0; y < h; y++) {
    const r = y * w;
    for (let x = 0; x < w; x++) {
      let s = 0;
      for (let j = -2; j <= 2; j++) s += k[j + 2] * m[r + Math.min(w - 1, Math.max(0, x + j))];
      tmp[r + x] = s;
    }
  }
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      let s = 0;
      for (let j = -2; j <= 2; j++) s += k[j + 2] * tmp[Math.min(h - 1, Math.max(0, y + j)) * w + x];
      out[y * w + x] = s;
    }
  }
  return out;
}

// ---------------------------------------------------------------- the view
export function createView3D(container, options = {}) {
  const opts = Object.assign({}, DEFAULTS, options);
  const assets = opts.assets.endsWith("/") ? opts.assets : opts.assets + "/";

  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.toneMappingExposure = 1.0;
  const cv = renderer.domElement;
  cv.style.cssText = "display:block;width:100%;height:100%;touch-action:none;outline:none";
  cv.tabIndex = 0;
  container.appendChild(cv);

  const scene = new THREE.Scene();
  const bg = new THREE.Color((getComputedStyle(container).getPropertyValue("--view3d-bg") || "").trim() || "#dfe3e8");
  scene.background = bg;
  const pmrem = new THREE.PMREMGenerator(renderer);
  const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environment = envTex;
  scene.environmentIntensity = 0.55;

  const camera = new THREE.PerspectiveCamera(40, 1.6, 8, 60000);
  camera.up.set(0, 0, 1);
  camera.position.set(-600, -600, 500);
  const controls = new OrbitControls(camera, cv);
  controls.enableDamping = true;
  controls.dampingFactor = 0.12;
  controls.minDistance = 80;
  controls.maxDistance = 30000;
  controls.maxPolarAngle = THREE.MathUtils.degToRad(88);
  controls.enabled = false;

  const hemi = new THREE.HemisphereLight(0xffffff, 0x8a7a66, 0.9);
  scene.add(hemi);
  const sun = new THREE.DirectionalLight(0xffffff, 2.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -420, right: 420, top: 420, bottom: -420, near: 50, far: 5000 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.6;
  scene.add(sun, sun.target);
  const fill = new THREE.DirectionalLight(0xdfe8ff, 0.5);
  fill.position.set(900, 700, 600);
  scene.add(fill);

  const world = new THREE.Group();          // mat, table, obstacles, trail
  scene.add(world);
  const robotRoot = new THREE.Group();
  scene.add(robotRoot);
  const spots = new THREE.Group();          // simulator sensor positions (robot frame)
  robotRoot.add(spots);

  // ---- state
  let track = null, trackObj = null, bounds = { x0: -500, y0: -500, x1: 500, y1: 500 };
  let frames = null, cols = 10, nRows = 0, geom = null, profile = null, geomKey = "";
  let sC = new Float64Array(0);            // distance rolled by the axle middle per row (mm)
  let model = null, modelKey = "", wantedKey = "", index = null;
  let t = 0, tEnd = 0, speed = 1, playingOwn = false, lastTs = 0;
  let mode = "chase", follow = true, chaseYaw = null, chaseDist = 520, snap = true;
  let dirtyUntil = 0, disposed = false, raf = 0;
  const pose = { x: 0, y: 0, h: 0, row: -1, frac: 0 };
  const lastPose = new THREE.Vector2(0, 0);
  const api = {};

  const dirty = (ms = 1500) => { dirtyUntil = Math.max(dirtyUntil, performance.now() + ms); };
  controls.addEventListener("change", () => dirty(400));

  // ---- trail ribbon
  const trailMat = new THREE.MeshBasicMaterial({ color: TRAIL, transparent: true, opacity: 0.85, depthWrite: false,
    polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
  let trail = null, trailRows = null;
  function buildTrail() {
    if (trail) { world.remove(trail); trail.geometry.dispose(); trail = null; }
    if (!opts.trail || nRows < 2) return;
    const xs = [], ys = [], rows = [];
    for (let i = 0; i < nRows; i++) {
      const x = frames[i * cols + 1], y = frames[i * cols + 2];
      if (!xs.length || Math.hypot(x - xs[xs.length - 1], y - ys[ys.length - 1]) >= 3) { xs.push(x); ys.push(y); rows.push(i); }
    }
    const n = xs.length;
    if (n < 2) return;
    const P = new Float32Array(n * 6), I = new Uint32Array((n - 1) * 6), w = 2.2;
    for (let i = 0; i < n; i++) {
      const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1);
      let dx = xs[b] - xs[a], dy = ys[b] - ys[a];
      const l = Math.hypot(dx, dy) || 1; dx /= l; dy /= l;
      P.set([xs[i] - dy * w, ys[i] + dx * w, 0.5, xs[i] + dy * w, ys[i] - dx * w, 0.5], i * 6);
      if (i < n - 1) I.set([2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2], i * 6);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(P, 3));
    g.setIndex(new THREE.BufferAttribute(I, 1));
    trail = new THREE.Mesh(g, trailMat);
    trail.renderOrder = 1;
    trailRows = Int32Array.from(rows);
    world.add(trail);
  }
  function updateTrail() {
    if (!trail) return;
    let lo = 0, hi = trailRows.length - 1;           // kept points up to the shown row
    while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (trailRows[mid] <= pose.row) lo = mid; else hi = mid - 1; }
    trail.geometry.setDrawRange(0, Math.max(0, lo) * 6);
  }

  // ---- sensor spots (the simulator's own positions; the mesh's sensors may sit a little elsewhere)
  const spotDisc = new THREE.CircleGeometry(7, 24), spotRing = new THREE.RingGeometry(7, 9, 24);
  const ringMat = new THREE.MeshBasicMaterial({ color: 0xff3b30, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -3 });
  let spotMats = [];
  function buildSpots() {
    spots.clear();
    spotMats.forEach((m) => m.dispose());
    spotMats = [];
    if (!opts.sensors || !geom || !geom.sensors) return;
    geom.sensors.forEach((s) => {
      const mat = new THREE.MeshBasicMaterial({ color: 0xebebeb, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -3 });
      const d = new THREE.Mesh(spotDisc, mat), r = new THREE.Mesh(spotRing, ringMat);
      d.position.set(+s[0], +s[1], 0.7); r.position.set(+s[0], +s[1], 0.7);
      d.renderOrder = r.renderOrder = 2;
      spots.add(d, r);
      spotMats.push(mat);
    });
  }
  function updateSpots() {
    if (!spotMats.length || pose.row < 0 || !geom || !geom.white) return;
    const b = pose.row * cols;
    spotMats.forEach((mat, i) => {
      if (7 + i >= cols) return;
      const raw = frames[b + 7 + i], w = +geom.white[i], k = +geom.black[i];
      const n = Math.max(0, Math.min(1, (raw - k) / Math.max(1e-6, w - k)));
      const v = (30 + 225 * n) / 255;
      mat.color.setRGB(v, v, v, THREE.SRGBColorSpace);
    });
  }

  // ---- track
  function buildTrack() {
    if (trackObj) {
      world.remove(trackObj);
      trackObj.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material) [].concat(o.material).forEach((m) => { if (m.map) m.map.dispose(); m.dispose(); }); });
      trackObj = null;
    }
    const grp = new THREE.Group();
    let W = 1000, H = 1000, cx = 0, cy = 0;
    if (track) {
      W = track.w * track.res; H = track.h * track.res;
      cx = track.x0 + W / 2; cy = track.y0 + H / 2;
      bounds = { x0: track.x0, y0: track.y0, x1: track.x0 + W, y1: track.y0 + H };
      const maxTex = Math.min(renderer.capabilities.maxTextureSize, 4096);
      const k = Math.min(4, maxTex / track.w, maxTex / track.h);   // up to 0.5 mm per texel (2 mm raster)
      const c = document.createElement("canvas");
      c.width = Math.max(1, Math.round(track.w * k)); c.height = Math.max(1, Math.round(track.h * k));
      const g = c.getContext("2d", { willReadFrequently: true });
      // the line raster, blurred a little, scaled up with bilinear smoothing and cut again at half coverage:
      // smooth edges instead of 2 mm stair steps, same place and width as the simulator's line
      const src = document.createElement("canvas");
      src.width = track.w; src.height = track.h;
      const sg = src.getContext("2d"), sim = sg.createImageData(track.w, track.h), bm = blurMask(lineMask(track), track.w, track.h);
      for (let i = 0; i < bm.length; i++) sim.data[4 * i + 3] = Math.round(255 * bm[i]);
      sg.putImageData(sim, 0, 0);
      g.imageSmoothingEnabled = true; g.imageSmoothingQuality = "low";
      g.drawImage(src, 0, 0, c.width, c.height);
      const im = g.getImageData(0, 0, c.width, c.height), d = im.data;
      const lr = parseInt(LINE.slice(1, 3), 16), lgc = parseInt(LINE.slice(3, 5), 16), lb = parseInt(LINE.slice(5, 7), 16);
      const mr = parseInt(MAT.slice(1, 3), 16), mg = parseInt(MAT.slice(3, 5), 16), mb = parseInt(MAT.slice(5, 7), 16);
      for (let i = 0; i < d.length; i += 4) {
        let a = (d[i + 3] / 255 - 0.44) / 0.12;
        a = a <= 0 ? 0 : a >= 1 ? 1 : a * a * (3 - 2 * a);
        d[i] = mr + (lr - mr) * a; d[i + 1] = mg + (lgc - mg) * a; d[i + 2] = mb + (lb - mb) * a; d[i + 3] = 255;
      }
      g.putImageData(im, 0, 0);
      const px = (x) => ((x - track.x0) / track.res) * k, py = (y) => ((y - track.y0) / track.res) * k;
      const dot = (p, col) => { g.fillStyle = col; g.beginPath(); g.arc(px(p[0]), py(p[1]), (18 / track.res) * k, 0, 2 * Math.PI); g.fill(); };
      if (track.start) dot(track.start, "#1f9d55");
      if (track.end) dot(track.end, "#d64535");
      const tex = new THREE.CanvasTexture(c);
      tex.flipY = false;                                  // canvas row 0 = lowest y, as the simulator's raster
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.anisotropy = renderer.capabilities.getMaxAnisotropy();
      const top = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.92, metalness: 0 });
      const edge = new THREE.MeshStandardMaterial({ color: 0xe9e9e4, roughness: 0.9 });
      const board = new THREE.Mesh(new THREE.BoxGeometry(W, H, 4), [edge, edge, edge, edge, top, edge]);
      board.position.set(cx, cy, -2);
      board.receiveShadow = true;
      grp.add(board);
      for (const [ox, oy, hl, hw, an] of track.obstacles || []) {
        const ob = new THREE.Mesh(new THREE.BoxGeometry(2 * hl, 2 * hw, 100), new THREE.MeshStandardMaterial({ color: 0xb5651d, roughness: 0.7 }));
        ob.position.set(ox, oy, 50); ob.rotation.z = an; ob.castShadow = true; ob.receiveShadow = true;
        grp.add(ob);
      }
    } else {
      bounds = { x0: -500, y0: -500, x1: 500, y1: 500 };
    }
    const D = Math.max(W, H);
    const table = new THREE.Mesh(new THREE.PlaneGeometry(W + 2 * D + 4000, H + 2 * D + 4000),
      new THREE.MeshStandardMaterial({ color: TABLE, roughness: 0.85 }));
    table.position.set(cx, cy, -4);
    table.receiveShadow = true;
    grp.add(table);
    scene.fog = new THREE.Fog(bg, 2.2 * D + 2500, 4.5 * D + 9000);
    trackObj = grp;
    world.add(grp);
    snap = true;
    dirty();
  }

  // ---- robot model
  function setModelObj(m, key) {
    if (model) {
      robotRoot.remove(model.group);
      // a simple robot owns its geometries; mesh robots share theirs through meshCache
      if (model.name === "simple") model.group.traverse((o) => { if (o.geometry) o.geometry.dispose(); });
    }
    model = m; modelKey = key;
    robotRoot.add(m.group);
    applyPose();
    dirty();
  }
  function pickMesh() {
    if (!index || !index.length || opts.model === "simple") return null;
    if (opts.model !== "auto") return index.find((m) => m.name === opts.model) || null;
    if (profile && /^ev3/i.test(profile)) return null;      // the meshes are SPIKE robots
    if (!geom || !geom.sensors) return index.find((m) => m.default) || index[0];
    const sx = Math.max(...geom.sensors.map((s) => +s[0]));
    let best = null, score = Infinity;
    for (const m of index) {
      const dt = Math.abs(m.wheel_track_mm - geom.axle), dw = Math.abs(m.wheel_diameter_mm - geom.wheel), ds = Math.abs(m.sensor_x_mm - sx);
      if (dt > 45 || dw > 20 || ds > 45) continue;
      if (dt + dw + ds < score) { best = m; score = dt + dw + ds; }
    }
    return best;
  }
  function chooseModel() {
    const m = pickMesh();
    const key = m ? "mesh:" + m.name : "simple:" + JSON.stringify(geom ? [geom.axle, geom.wheel, geom.sensors, geom.body] : null) + (profile && /^ev3/i.test(profile) ? "ev3" : "");
    if (key === modelKey || key === wantedKey) return;
    wantedKey = key;
    if (!m) { setModelObj(simpleRobot(geom || { axle: 205, wheel: 80, sensors: [[170, 23], [170, -23], [170, 0]] }, !!(profile && /^ev3/i.test(profile))), key); return; }
    if (!model) setModelObj(simpleRobot(geom || { axle: m.wheel_track_mm, wheel: m.wheel_diameter_mm, sensors: [[m.sensor_x_mm, 0]] }), "simple:loading");
    return loadMesh(assets + m.file).then((mesh) => {
      if (wantedKey === key && !disposed) setModelObj(meshRobot(mesh), key);
    }).catch((e) => {
      console.warn("view3d: robot mesh not loaded, using a simple robot:", e.message || e);
      if (wantedKey === key && !disposed) setModelObj(simpleRobot(geom || { axle: 205, wheel: 80, sensors: [[170, 0]] }), "simple:fallback");
    });
  }

  // ---- pose
  function rowAt(tt) {
    let lo = 0, hi = nRows - 1;
    while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (frames[mid * cols] <= tt) lo = mid; else hi = mid - 1; }
    return lo;
  }
  function computePose() {
    if (nRows > 0) {
      const i = rowAt(t), b = i * cols;
      let f = 0;
      if (i < nRows - 1) { const t0 = frames[b], t1 = frames[b + cols]; f = t1 > t0 ? Math.max(0, Math.min(1, (t - t0) / (t1 - t0))) : 0; }
      const n = i < nRows - 1 ? b + cols : b;
      pose.x = frames[b + 1] + (frames[n + 1] - frames[b + 1]) * f;
      pose.y = frames[b + 2] + (frames[n + 2] - frames[b + 2]) * f;
      pose.h = frames[b + 6] + (frames[n + 6] - frames[b + 6]) * f;
      pose.row = i; pose.frac = f;
    } else if (track && track.start) {
      pose.x = track.start[0]; pose.y = track.start[1]; pose.h = track.heading || 0; pose.row = -1; pose.frac = 0;
    } else { pose.x = 0; pose.y = 0; pose.h = 0; pose.row = -1; }
  }
  function applyPose() {
    computePose();
    robotRoot.position.set(pose.x, pose.y, 0);
    robotRoot.rotation.set(0, 0, pose.h);
    if (model) {
      let sc = 0, dh = 0;
      if (pose.row >= 0) {
        const i = pose.row, j = Math.min(nRows - 1, i + 1);
        sc = sC[i] + (sC[j] - sC[i]) * pose.frac;
        dh = pose.h - frames[6];
      }
      const half = model.wheelTrack / 2;
      const s = { L: sc - dh * half, R: sc + dh * half, C: sc };
      for (const sp of model.spinners) sp.pivot.rotation.y = sp.scale * s[sp.source];
    }
    updateTrail();
    updateSpots();
  }
  function computeDistances() {
    sC = new Float64Array(nRows);
    for (let i = 1; i < nRows; i++) {
      const a = (i - 1) * cols, b = i * cols;
      const hm = (frames[a + 6] + frames[b + 6]) / 2;
      sC[i] = sC[i - 1] + (frames[b + 1] - frames[a + 1]) * Math.cos(hm) + (frames[b + 2] - frames[a + 2]) * Math.sin(hm);
    }
  }

  // ---- cameras
  function arenaView() {
    const cx = (bounds.x0 + bounds.x1) / 2, cy = (bounds.y0 + bounds.y1) / 2;
    const w = bounds.x1 - bounds.x0, h = bounds.y1 - bounds.y0;
    const vf = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    const dist = 1.06 * Math.max(h / 2 / vf, w / 2 / (vf * camera.aspect));
    return { target: new THREE.Vector3(cx, cy, 0), pos: new THREE.Vector3(cx, cy - dist * 0.05, dist) };
  }
  function updateCamera(dt) {
    if (mode === "chase") {
      const k = snap ? 1 : 1 - Math.exp(-dt / 0.35);
      if (chaseYaw === null || snap) chaseYaw = pose.h;
      let d = pose.h - chaseYaw;
      d = Math.atan2(Math.sin(d), Math.cos(d));
      chaseYaw += d * k;
      const c = Math.cos(chaseYaw), s = Math.sin(chaseYaw);
      const tgt = new THREE.Vector3(pose.x + c * 110, pose.y + s * 110, 40);
      const want = new THREE.Vector3(pose.x - c * chaseDist, pose.y - s * chaseDist, chaseDist * 0.62);
      camera.position.copy(want);
      camera.lookAt(tgt);
      if (Math.abs(d) > 1e-3) dirty(300);
    } else if (mode === "top") {
      const v = arenaView();
      camera.position.copy(v.pos);
      camera.lookAt(v.target);
    } else {
      if (follow) {
        const dx = pose.x - lastPose.x, dy = pose.y - lastPose.y;
        if (dx || dy) { camera.position.x += dx; camera.position.y += dy; controls.target.x += dx; controls.target.y += dy; }
      }
      controls.update();
    }
    lastPose.set(pose.x, pose.y);
    snap = false;
    // the sun follows the robot so its shadow stays sharp
    sun.position.set(pose.x - 520, pose.y - 760, 1500);
    sun.target.position.set(pose.x, pose.y, 0);
  }
  function setCamera(m, o = {}) {
    mode = ["chase", "top", "orbit"].includes(m) ? m : "chase";
    if (o.follow !== undefined) follow = !!o.follow;
    controls.enabled = mode === "orbit";
    if (mode === "orbit") {
      computePose();
      controls.target.set(pose.x, pose.y, 30);
      if (camera.position.distanceTo(controls.target) > 4000 || camera.position.z < 20) {
        const c = Math.cos(pose.h), s = Math.sin(pose.h);
        camera.position.set(pose.x - 420 * c + 260 * s, pose.y - 420 * s - 260 * c, 330);
      }
      controls.update();
    }
    snap = true;
    lastPose.set(pose.x, pose.y);
    dirty();
  }
  cv.addEventListener("pointerdown", () => cv.focus({ preventScroll: true }));
  cv.addEventListener("wheel", (e) => {
    if (mode !== "chase" || document.activeElement !== cv) return;   // the page scrolls until the view is clicked
    e.preventDefault();
    chaseDist = Math.max(160, Math.min(4000, chaseDist * Math.exp(e.deltaY * 0.0012)));
    dirty();
  }, { passive: false });

  // ---- size and loop
  function resize() {
    const w = Math.max(1, container.clientWidth), h = Math.max(1, container.clientHeight);
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    dirty();
  }
  const ro = typeof ResizeObserver !== "undefined" ? new ResizeObserver(resize) : null;
  if (ro) ro.observe(container); else window.addEventListener("resize", resize);

  function frame(ts) {
    if (disposed) return;
    raf = requestAnimationFrame(frame);
    const dt = lastTs ? Math.min(0.1, (ts - lastTs) / 1000) : 0;
    lastTs = ts;
    if (playingOwn && nRows) {
      const t1 = Math.min(t + dt * speed, tEnd);
      if (t1 !== t) { t = t1; applyPose(); dirty(300); if (api.onTime) api.onTime(t); }
      if (t >= tEnd) playingOwn = false;
    }
    const visible = container.clientWidth > 0 && container.clientHeight > 0 && !document.hidden;
    if (!visible || performance.now() > dirtyUntil) return;
    updateCamera(dt);
    renderer.render(scene, camera);
  }

  // ---- API
  Object.assign(api, {
    setTrack(tk) {
      if (tk === track) return;
      track = tk || null;
      buildTrack();
      applyPose();
    },
    setRobot(g, prof) {
      // compared by content: app.js robotGeom() makes a new object on every call
      const key = g ? JSON.stringify([g.sensors, g.axle, g.wheel, g.body, g.white, g.black, prof || null]) : "";
      if (key === geomKey) { geom = g || null; return; }
      geomKey = key;
      geom = g || null; profile = prof || null;
      buildSpots();
      chooseModel();
      dirty();
    },
    setRun(fr, meta) {
      if (!fr || !meta) {
        if (frames) { frames = null; nRows = 0; sC = new Float64Array(0); tEnd = 0; t = 0; buildTrail(); applyPose(); snap = true; dirty(); }
        return;
      }
      const c = meta.cols || cols, n = Math.floor(fr.length / c);
      if (meta.robot) api.setRobot(meta.robot, meta.profile);
      if (fr === frames && n === nRows && c === cols) return;
      const fresh = !frames || fr.length < (frames ? frames.length : 0) || (nRows && fr[0] !== frames[0]);
      frames = fr; cols = c; nRows = n;
      tEnd = n ? frames[(n - 1) * cols] : 0;
      computeDistances();
      buildTrail();
      if (fresh) snap = true;
      applyPose();
      dirty();
    },
    seek(tt) {
      tt = Math.max(0, +tt || 0);
      if (tt === t) return;
      const jump = Math.abs(tt - t) > 0.5;
      t = tt;
      applyPose();
      if (jump && mode === "chase") snap = true;
      dirty(400);
    },
    time: () => t,
    duration: () => tEnd,
    play() { if (nRows) { if (t >= tEnd - 1e-6) t = 0; playingOwn = true; dirty(); } },
    pause() { playingOwn = false; },
    playing: () => playingOwn,
    setSpeed(x) { speed = Math.max(0.01, +x || 1); },
    setCamera,
    setModel(name) { opts.model = name || "auto"; modelKey = wantedKey = ""; chooseModel(); },
    info: () => ({ model: model ? model.name : null, modelKey, wheelTrack: model ? model.wheelTrack : null,
      dims: model ? model.dims : null, camera: mode, rows: nRows, time: t, duration: tEnd }),
    three: { THREE, scene, camera, renderer, controls, robot: robotRoot },   // for debugging
    resize,
    render() { updateCamera(0); renderer.render(scene, camera); },
    dispose() {
      disposed = true;
      cancelAnimationFrame(raf);
      if (ro) ro.disconnect(); else window.removeEventListener("resize", resize);
      controls.dispose();
      scene.traverse((o) => {
        if (o.geometry) o.geometry.dispose();
        if (o.material) [].concat(o.material).forEach((m) => { if (m.map) m.map.dispose(); });
      });
      envTex.dispose(); pmrem.dispose();
      renderer.dispose();
      cv.remove();
    },
  });

  api.ready = fetch(assets + "robots.json").then((r) => (r.ok ? r.json() : [])).catch(() => []).then((list) => {
    index = Array.isArray(list) ? list : (list.robots || []);
    modelKey = wantedKey = "";
    return chooseModel();
  });
  if (!model) setModelObj(simpleRobot({ axle: 205, wheel: 80, sensors: [[170, 23], [170, -23], [170, 0]] }), "simple:start");
  buildTrack();
  resize();
  setCamera(opts.camera);
  raf = requestAnimationFrame(frame);
  return api;
}
