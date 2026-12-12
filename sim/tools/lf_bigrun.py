# 라인(LF) 큰 트랙(2026-11-13 영상에서 뽑은 한 바퀴 12.4 m, sim/viz/lf_big_track.json)에서 학생 코드·완성판을 보정 시뮬로
#   python3 sim/tools/lf_bigrun.py 설정.json [결과.json]
#   출발 눈금 2 m 앞에서 달려 들어와, 눈금 → 다음 눈금까지의 한 바퀴 시간을 잰다 (실기 영상 2배 완성판 16.4초 ↔ 시뮬 15.6초)
#  설정 = {"worlds": N, "tracks": ["big"], "cases": [{"name", "kind": "stu"|"fin", "path", "subs": [[옛,새]], "robot": "167"|"2x", "over": {}, "fwd": 170}]}
#  정밀 모드(3D 물리): 경우에 "precise": true 를 넣으면 프로파일 spike_2x 의 3D 모형으로 달린다 (MuJoCo 가 있는 파이썬으로 실행).
#    월드 k = 실기 기록에 맞춘 값 묶음 k번 + 그날 조건(마찰·배터리)은 범위에서. "world": -1 이면 모든 판이 가장 잘 맞은 값 하나로.
#    센서 잡음·늦음과 출발 위치는 빠른 모드의 월드 k 와 같다. 센서 배선이 C·B·A 인 파일이면 "over": {"sensor_ports": ["C", "B", "A"]}
import sys, os, json, io, contextlib, math, multiprocessing as mp
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCR = ROOT
sys.path.insert(0, ROOT + "/sim"); sys.path.insert(0, ROOT + "/student/spike")
import numpy as np, core, eval_lf3 as EV
G2 = {"gear_ratio": 2.0, "motor_tau_s": 0.115, "motor_tau_dn_s": 0.115, "yaw_tau_s": 0.057}
ROBOTS = {"167": ({}, 1.0, 0.0), "2x": (G2, 1.24, 8.0)}
RUNUP, OVER = 2000.0, 400.0
_BIG = {}
def load_big(line_width_mm, name="big"):
    if name not in _BIG:
        d = json.load(open(os.path.join(ROOT, "sim", "viz", "lf_big_track.json")))
        k = float(name.split("@")[1]) if "@" in name else 1.0
        lp = np.array(d["path"], float) * k
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(lp, axis=0).T))]
        L = float(s[-1])
        t = np.arange(-RUNUP, L + OVER, 2.0)
        path = np.stack([np.interp(t % L, s, lp[:, 0]), np.interp(t % L, s, lp[:, 1])], 1)
        tr = core.Track(path, line_width_mm, stamp_pts=np.array(d["ticks"], float) * k)
        tr.loop_len = L
        _BIG[name] = tr
    return _BIG[name]
core.TRACK_LOADERS["big"] = load_big
_mk = core.make_track
def make_track(name="main", line_width_mm=19.0):
    if name.startswith("big"):
        return load_big(line_width_mm, name)
    return _mk(name, line_width_mm)
core.make_track = make_track

class _Rec:
    """4 ms 마다 (시각, 진행, 좌우 duty, 위치, 방향)을 남긴다."""
    def __init__(self, *a, **k):
        self.ps = []; self._nx = 0.0
        super().__init__(*a, **k)
    def _check_progress(self):
        try:
            super()._check_progress()
        finally:
            if self.t >= self._nx:
                self._nx += 0.004
                self.ps.append((self.t, float(self.track.s[self._pi]), self._side_fwd('L'), self._side_fwd('R'), self.x, self.y, self.h))

class Sim2(_Rec, core.Sim):
    pass

def sim3_class():
    import sim3d
    class Sim3(_Rec, sim3d.Sim3D):
        pass
    return sim3d, Sim3

def fin_src(path, subs):
    s = open(os.path.join(ROOT, path), encoding="utf-8").read()
    s = s.replace("RAW_MODE = True ", "RAW_MODE = False ").replace("AUTO_STOP=True", "AUTO_STOP=False").replace("BB_PRINT=True", "BB_PRINT=False")
    s = s.replace("VALUE=[68, 12, 72, 12, 116, 12]", "VALUE=[34, 6, 22, 3, 21, 3]")
    for a, b in subs:
        assert a in s, a
        s = s.replace(a, b)
    a = "        steering_dc(steer, power)\n\n\n"
    assert s.count(a) == 1
    return s.replace(a, "        STP.append((now, 1 if was_off else 0))\n" + a)

CK = 250.0
def one(job):
    c, track, k, limit = job
    over, wmul, lagadd = ROBOTS[c.get("robot", "2x")]
    over = dict(over, **c.get("over", {}))
    wmul = c.get("wmul", wmul); lagadd = c.get("lagadd", lagadd)
    base = EV.base_profile("spike_3s_geo2", c.get("fwd", 170))
    base = dict(base, **over)
    if c.get("precise"):
        base = dict(core.load_profile("spike_2x"), **c.get("over", {}))
    if c["kind"] == "stu" and "sensor_ports" not in over:
        base = dict(base, sensor_ports=["A", "C", "B"])     # 학생용 SPIKE robot.py의 배선: 좌 A · 우 C · 가운데 B
    a = dict(noise=[0.3, 2.0], lag=[3, 8], cmdlag=[0, 35], imulag=[0, 20], weff=[1.4, 1.6], wob=[0.005, 0.035])
    p, off = EV.world(base, k, a)
    p = dict(p, w_eff_scale=p["w_eff_scale"] * wmul, cmd_lag_ms=p.get("cmd_lag_ms", 0) + lagadd)
    p = dict(p, **c.get("force", {}))
    tr = core.make_track(track, p["line_width_mm"])
    if c.get("precise"):
        sim3d, Sim3 = sim3_class()
        sim = Sim3(p, tr, world=dict(sim3d.robot_of(p).world(c.get("world", k)), **c.get("world_set", {})),
                   start_lateral_mm=off, time_limit_s=limit, seed=k)
    else:
        sim = Sim2(p, tr, start_lateral_mm=off, time_limit_s=limit, seed=k)
    sim.LOST_MM = c.get("lost_mm", 450)
    core.SIM = sim
    LOSTREC = []
    if c["kind"] == "stu":
        sys.modules.pop("robot", None)
        import robot as body
        body.RAW_MODE = False
        body.SIM_VALUE = [v for wb in zip(base["sensor_white"], base["sensor_black"]) for v in wb]
        osense = body.Robot.sense
        def sense(self):
            r = osense(self); LOSTREC.append((core.SIM.t, 0 if self.line else 1)); return r
        body.Robot.sense = sense
        src = open(os.path.join(ROOT, c["path"]), encoding="utf-8").read()
        for x, y in c.get("subs", []):
            assert x in src, (c["path"], x)
            src = src.replace(x, y)
        g = {"__name__": "__main__"}
        fname = os.path.abspath(os.path.join(ROOT, c["path"]))
    else:
        src = fin_src(c["path"], c.get("subs", []))
        g = {"__name__": "__main__", "STP": []}
        fname = c["name"]
    err = None
    with contextlib.redirect_stdout(io.StringIO()):
        try:
            exec(compile(src, fname, "exec"), g)
        except (core.SimDone, SystemExit):
            pass
        except Exception as e:                       # 프로그램 오류는 결과에 남김
            err = repr(e)
    if c["kind"] == "stu":
        body.Robot.sense = osense
    else:
        LOSTREC = [(t / 1000.0, o) for t, o in g["STP"]]
    r = sim.result or {}
    P = np.array(sim.ps, float)
    res = {"name": c["name"], "track": track, "k": k, "reason": err or r.get("reason"), "prog": 0.0, "lap": float("nan")}
    if c.get("dump"):
        np.save("dump_%s_%d.npy" % (c["dump"], k), P)                 # 실행한 폴더에 궤적 저장
    if len(P) > 50:
        L = tr.loop_len if hasattr(tr, "loop_len") else tr.length
        s = np.maximum.accumulate(P[:, 1]); t = P[:, 0]
        res["prog"] = float((s[-1] - RUNUP) / L)
        if s[-1] >= RUNUP + L:
            cks = RUNUP + np.arange(0, L + 1, CK)
            # s가 처음 넘는 시각
            idx = np.searchsorted(s, np.r_[cks, RUNUP + L])
            idx = np.minimum(idx, len(t) - 1)
            tt = t[idx]
            res["lap"] = float(tt[-1] - tt[0]); res["ck"] = (tt[:-1] - tt[0]).round(3).tolist()
            sel = (t >= tt[0]) & (t <= tt[-1])
            dt = np.gradient(t)[sel]; T = dt.sum()
            fw = (P[sel, 2] + P[sel, 3]) / 200.0
            res["fwd"] = float((dt * fw).sum() / T)
            res["rev"] = float((dt * ((P[sel, 2] < -1) | (P[sel, 3] < -1))).sum() / T)
            if LOSTREC:
                Lr = np.array(LOSTREC, float)
                lost = np.interp(t[sel], Lr[:, 0], Lr[:, 1])
                res["lost"] = float((dt * (lost > 0.5)).sum() / T)
    return res

if __name__ == "__main__":
    cfg = json.load(open(sys.argv[1], encoding="utf-8"))
    jobs = [(c, tr, k, cfg.get("limit", 60.0)) for c in cfg["cases"] for tr in cfg["tracks"] for k in range(cfg["worlds"])]
    with mp.Pool(max(1, os.cpu_count() - 1)) as pool:
        res = pool.map(one, jobs, chunksize=1)
    out = {}
    for tr in cfg["tracks"]:
        t0 = core.make_track(tr, 19.0)
        print("== 트랙", tr, "한 바퀴 %.2f m" % (getattr(t0, "loop_len", t0.length) / 1000))
        for c in cfg["cases"]:
            rows = [r for r in res if r["name"] == c["name"] and r["track"] == tr]
            fin = [r for r in rows if r["lap"] == r["lap"]]
            laps = sorted(r["lap"] for r in fin)
            med = laps[len(laps) // 2] if laps else float("nan")
            f = lambda q: np.mean([r[q] for r in fin if q in r]) if any(q in r for r in fin) else float("nan")
            bad = sorted(int(100 * r["prog"]) for r in rows if r["lap"] != r["lap"])
            errs = sorted(set(str(r["reason"]) for r in rows if r["lap"] != r["lap"]))
            print("%-36s 완주 %2d/%d  한 바퀴 %5.2f초 (%.2f~%.2f) | 놓친 시간 %2.0f%% · 바퀴 역회전 %2.0f%% · 앞으로 가는 힘 %2.0f%% | 못 간 판 %s %s" % (
                c["name"], len(fin), len(rows), med, laps[0] if laps else float("nan"), laps[-1] if laps else float("nan"),
                100 * f("lost"), 100 * f("rev"), 100 * f("fwd"), bad[:8], errs[:3]), flush=True)
            if fin:
                out[c["name"] + "|" + tr] = {"lap": med, "ck": np.median(np.array([r["ck"] for r in fin]), axis=0).round(3).tolist()}
    if len(sys.argv) > 2:
        json.dump(out, open(sys.argv[2], "w"), ensure_ascii=False)
