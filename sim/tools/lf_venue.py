# 경기장 트랙(사진에서 읽은 7.16 m 한 바퀴)에서 완성판·학생 코드를 달림. lf_bigrun의 실행기를 그대로 쓰고 트랙만 바꿈
import sys, os, json, importlib.util, multiprocessing as mp
ROOT = "/Users/ijunsu/Documents/Documents/linefollowing"
spec = importlib.util.spec_from_file_location("lfb", ROOT + "/sim/tools/lf_bigrun.py")
lfb = importlib.util.module_from_spec(spec); spec.loader.exec_module(lfb)
core, np, EV = lfb.core, lfb.np, lfb.EV
_V = {}


def load_venue(line_width_mm, name="venue"):
    if name not in _V:
        d = json.load(open(os.path.join(ROOT, "sim", "viz", "lf_venue_track.json")))
        k = float(name.split("@")[1].replace("_r", "")) if "@" in name else 1.0   # venue@1.45 = 트랙을 1.45배로 (매트 크기 가정이 다를 때)
        lp = np.array(d["path"], float) * k
        if name.endswith("_r"):
            lp = lp[::-1].copy()                      # 반대 방향으로 도는 경우
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(np.vstack([lp, lp[:1]]), axis=0).T))]
        lp = np.vstack([lp, lp[:1]])
        L = float(s[-1])
        t = np.arange(-lfb.RUNUP, L + lfb.OVER, 2.0)
        path = np.stack([np.interp(t % L, s, lp[:, 0]), np.interp(t % L, s, lp[:, 1])], 1)
        tr = core.Track(path, line_width_mm)
        tr.loop_len = L
        _V[name] = tr
    return _V[name]


_mk0 = lfb.make_track


def make_track(name="main", line_width_mm=19.0):
    if name.startswith("venue"):
        return load_venue(line_width_mm, name)
    return _mk0(name, line_width_mm)


core.make_track = make_track
lfb.make_track = make_track
# 로봇 모형
REAL = {"gear_ratio": 2.0, "motor_tau_s": 0.115, "motor_tau_dn_s": 0.115, "yaw_tau_s": 0.08, "yaw_tau_dn_s": 0.035, "line_width_mm": 15.0}
SP2 = dict(REAL, sensor_ports=["A", "C", "B"])        # SPIKE 2배 (실기 블랙박스에 맞춘 모형), 센서 좌 A · 우 C · 가운데 B
_base0 = EV.base_profile
STATE = {"ev3": False}


def base_profile(prof, fwd):
    if STATE["ev3"]:
        return dict(core.load_profile("ev3_3s_geo"))
    return _base0(prof, fwd)


EV.base_profile = base_profile
lfb.ROBOTS["sp2"] = ({}, 1.067, 8.0)
lfb.ROBOTS["ev3x2"] = ({}, 1.067, 8.0)


def one(job):
    c = job[0]
    STATE["ev3"] = c.get("robot") == "ev3x2"
    c = dict(c)
    c["over"] = dict(SP2 if c.get("robot") == "sp2" else dict(REAL), **c.get("over", {}))
    if "@" in job[1]:
        c["over"]["line_width_mm"] = 20.0          # 크게 잡은 트랙은 선 폭 20 mm로 봄
    if "cmdlag" in c:
        pass
    r = lfb.one((c,) + tuple(job[1:]))
    return r


def summarize(rows):
    laps = sorted(r["lap"] for r in rows if r["lap"] == r["lap"])
    why = {}
    for r in rows:
        k = str(r["reason"])[:20]
        why[k] = why.get(k, 0) + 1
    T = [r["lap"] if r["lap"] == r["lap"] else 14.0 + 6.0 * (1.0 - max(0.0, min(1.0, r["prog"]))) for r in rows]
    return dict(fin=len(laps), n=len(rows), med=laps[len(laps) // 2] if laps else float("nan"), best=laps[0] if laps else float("nan"),
                score=float(np.mean(T)), why=why, prog=float(np.mean([max(0, min(1, r["prog"])) for r in rows])))


def run(cases, ks, tracks=("venue",), limit=30.0, pool=None):
    jobs = [(c, tr, k, limit) for c in cases for tr in tracks for k in ks]
    own = pool is None
    pool = pool or mp.Pool(max(1, os.cpu_count() - 1))
    res = pool.map(one, jobs, chunksize=1)
    if own:
        pool.close()
    return {c["name"]: summarize([r for r in res if r["name"] == c["name"]]) for c in cases}


def show(out, cases):
    for c in cases:
        s = out[c["name"]]
        print("%-46s 완주 %2d/%2d  중앙 %6.2f초  최소 %5.2f  점수 %6.2f  %s" % (c["name"], s["fin"], s["n"], s["med"], s["best"], s["score"], s["why"]), flush=True)


VS = [["VALUE=[53, 12, 82, 12, 51, 12]", "VALUE=[34, 6, 22, 3, 21, 3]"], ["SWEEP_CAL = True ", "SWEEP_CAL = False "]]
VE = [["VALUE=[28, 3, 31, 3, 28, 4]", "VALUE=[34, 6, 22, 3, 21, 3]"], ["SWEEP_CAL = True ", "SWEEP_CAL = False "]]

if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    cases = [{"name": "SPIKE 2배 v6s", "kind": "fin", "path": "dist/spike_final_2x_v6s_abc.py", "robot": "sp2", "subs": VS},
             {"name": "SPIKE 2배 v4s", "kind": "fin", "path": "dist/spike_final_2x_v4s_abc.py", "robot": "sp2", "subs": VS},
             {"name": "EV3 v6s (YAW_ENC_K 그대로)", "kind": "fin", "path": "dist/ev3_final_v6s.py", "robot": "ev3x2", "subs": VE},
             {"name": "EV3 v4s", "kind": "fin", "path": "dist/ev3_final_v4s.py", "robot": "ev3x2", "subs": VE}]
    for tr in ("venue", "venue_r"):
        print("트랙", tr)
        show(run(cases, list(range(n)), tracks=(tr,)), cases)
