// Web Worker: runs the Python simulator in Pyodide so the page stays responsive.
// Robots and arenas are passed as JSON text (see web/runner.py).
// Messages in:  init · track {arena, robot} · fields {name} · random {level, seed} · run {...} · eval {...}
// Messages out: status · ready · track · fields · randomSpec · robot · frames · console · result · world · eval_done · error
const PYODIDE_URL = "https://cdn.jsdelivr.net/pyodide/v0.29.5/full/";
// Precise mode (3D physics): MuJoCo built for the browser, the same version the robot model was fitted with.
// About 6 MB, loaded only when a precise run is asked for.
const MUJOCO_URL = "https://cdn.jsdelivr.net/npm/@mujoco/mujoco@4.1.0/mujoco.js";
importScripts(PYODIDE_URL + "pyodide.js");

let py = null;
let mujoco = null;

// What sim/sim3d/engine.py (JsEngine) calls. One model per run; state() and step() fill the same 20 numbers as
// the Python engine: time, body position and attitude, rotor and wheel angles, body and joint speeds, gyro z.
function makeBridge(mj) {
  const held = {};
  let next = 1;
  function read(o) {
    const d = o.data, s = o.state, qp = d.qpos, qv = d.qvel, nq = o.qi.length, nv = o.vi.length;
    s[0] = d.time;
    for (let i = 0; i < nq; i++) s[1 + i] = qp[o.qi[i]];
    for (let i = 0; i < nv; i++) s[1 + nq + i] = qv[o.vi[i]];
    s[1 + nq + nv] = d.sensordata[o.gz];
    return s;
  }
  return {
    create(xml, qi, vi, gz) {
      const model = mj.MjModel.from_xml_string(xml);
      const data = new mj.MjData(model);
      const o = { model, data, qi: Array.from(qi), vi: Array.from(vi), gz, state: new Float64Array(20) };
      const nu = model.nu, g = model.actuator_gainprm, b = model.actuator_biasprm;
      o.ng = g.length / nu; o.nb = b.length / nu;
      o.gain = Array.from({ length: nu }, (_, i) => g[i * o.ng]);
      o.bias = Array.from({ length: nu }, (_, i) => b[i * o.nb + 2]);
      mj.mj_forward(model, data);
      held[next] = o;
      return next++;
    },
    state(h) { return read(held[h]); },
    step(h, n, left, right) {
      const o = held[h], c = o.data.ctrl;
      c[0] = left; c[1] = right;
      for (let i = 0; i < n; i++) mj.mj_step(o.model, o.data);
      return read(o);
    },
    coast(h, side, on) {
      // a released motor: no drive and no electric braking
      const o = held[h];
      o.model.actuator_gainprm[side * o.ng] = on ? 0 : o.gain[side];
      o.model.actuator_biasprm[side * o.nb + 2] = on ? 0 : o.bias[side];
    },
    free(h) {
      const o = held[h];
      if (!o) return;
      delete held[h];
      o.data.delete(); o.model.delete();
    },
    freeAll() { for (const h of Object.keys(held)) this.free(h); },
  };
}

async function loadPhysics() {
  if (mujoco) return;
  postMessage({ type: "status", key: "loadingPhysics" });
  let mj;
  try {
    const mod = await import(MUJOCO_URL);
    mj = await mod.default();
  } catch (err) {
    throw new Error("Could not load the 3D physics (MuJoCo) for precise mode: " + (err && err.message ? err.message : err));
  }
  mujoco = mj;
  self.mjBridge = makeBridge(mujoco);
}

async function init() {
  postMessage({ type: "status", key: "loadingPython" });
  py = await loadPyodide({ indexURL: PYODIDE_URL });
  postMessage({ type: "status", key: "loadingNumpy" });
  await py.loadPackage("numpy");
  postMessage({ type: "status", key: "loadingSim" });
  const bundle = await (await fetch("sim_bundle.json")).json();
  for (const [path, text] of Object.entries(bundle)) {
    const full = "/sim/" + path;
    py.FS.mkdirTree(full.substring(0, full.lastIndexOf("/")));
    py.FS.writeFile(full, text);
  }
  py.runPython("import sys; sys.path.insert(0, '/sim'); import runner");
  const info = py.runPython("runner.info()").toJs({ dict_converter: Object.fromEntries });
  postMessage({ type: "ready", info });
}

function call(name, kwargs) {
  const fn = py.globals.get("runner")[name];
  const out = fn.callKwargs(kwargs);
  const js = out && out.toJs ? out.toJs({ dict_converter: Object.fromEntries }) : out;
  if (out && out.destroy) out.destroy();
  return js;
}

self.onmessage = async (e) => {
  const m = e.data;
  try {
    if (m.type === "init") {
      await init();
    } else if (m.type === "track") {
      const t = call("track_image", { arena_json: m.arena, robot_json: m.robot });
      postMessage({ type: "track", key: m.key, image: t });
    } else if (m.type === "fields") {
      postMessage({ type: "fields", name: m.name, fields: JSON.parse(call("robot_fields", { name: m.name })) });
    } else if (m.type === "builtin") {
      postMessage({ type: "builtinSpec", name: m.name, spec: JSON.parse(call("builtin_spec", { name: m.name })) });
    } else if (m.type === "random") {
      postMessage({ type: "randomSpec", level: m.level, seed: m.seed, spec: JSON.parse(call("random_spec", { level: m.level, seed: m.seed })) });
    } else if (m.type === "run") {
      if (m.precise) { await loadPhysics(); postMessage({ type: "status", key: "physicsReady" }); }
      call("run_program", {
        code: m.code, robot: m.robot, arena_: m.arena, offset: m.offset, seed: m.seed, lost: m.lost, limit: m.limit,
        precise: !!m.precise,
      });
    } else if (m.type === "eval") {
      if (m.precise) { await loadPhysics(); postMessage({ type: "status", key: "physicsReady" }); }
      call("evaluate", { code: m.code, robot: m.robot, arena_: m.arena, worlds: m.worlds, lost: m.lost, limit: m.limit,
        precise: !!m.precise });
    }
  } catch (err) {
    if (self.mjBridge) self.mjBridge.freeAll();
    const msg = String(err && err.message ? err.message : err);
    // Python errors arrive as a full traceback: keep the last line (the error itself) for the page
    const last = msg.trim().split("\n").pop().replace(/^(ValueError|KeyError|FileNotFoundError): /, "");
    postMessage({ type: "error", context: m.type, key: m.key, message: last, detail: msg });
  }
};
