# 학생용 코드(student/main.py의 값 SPEED·KP·DAMP·RECOVER)를 로봇 모형별로 달려 흔들림·완주·시간을 잼 (2026-11-14, 볼캐스터 질문)
#   python3 sim/tools/lf_stu_wobble.py 후보.txt 모형[,모형] [판 수 16] [small|big] [첫 판 번호 100]
#   후보.txt = [("이름", dict(SPEED=100, KP=1.2)), ...]   (기본값: SPEED 60 · KP 2.0 · DAMP 0.15 · RECOVER 70)
#   모형: now = 실기 블랙박스에 맞춘 2배 로봇(고정 앞바퀴) · caster = 볼캐스터 가정(회전 손실 1.25) · caster2 = 더 미끄러운 가정(1.1)
#         167now · 167caster = 기어 1.67배 로봇
#   small = main·hard·rightangle 트랙, big = 큰 트랙(교차로에서 곧게 가는 한 줄을 더한 학생 코드)
#   출력: 완주 수 · 중앙 시간 · 라인을 놓친 시간 비율 · 초당 놓친 횟수 · 라인이 센서 밑에서 좌우로 넘어간 횟수 · 몸이 좌우로 흔들린 횟수(회전 속도 ±80°/s)
import sys, os, io, contextlib, math, json, multiprocessing as mp, importlib.util
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
spec = importlib.util.spec_from_file_location("lfb", ROOT + "/sim/tools/lf_bigrun.py")
lfb = importlib.util.module_from_spec(spec); spec.loader.exec_module(lfb)
core, np, EV = lfb.core, lfb.np, lfb.EV
REAL = {"gear_ratio": 2.0, "motor_tau_s": 0.115, "motor_tau_dn_s": 0.115, "yaw_tau_s": 0.08, "yaw_tau_dn_s": 0.035}
MODELS = {  # 이름: (프로파일 덮어쓰기, 회전 손실 배수, 명령 지연 범위, 지연 더하기)
    "now": (REAL, 1.067, [26, 38], 8.0),                                                  # 실기 블랙박스에 맞춘 2배 로봇 (회전 손실 약 1.6)
    "caster": (dict(REAL, yaw_tau_s=0.06, yaw_tau_dn_s=0.03), 0.8336, [26, 38], 8.0),     # 볼캐스터 가정: 회전 손실 1.25, 회전이 더 빨리 붙고 빠짐
    "caster2": (dict(REAL, yaw_tau_s=0.05, yaw_tau_dn_s=0.05), 0.733, [26, 38], 8.0),     # 더 미끄러운 가정: 손실 1.1, 회전이 잘 안 죽음
    "167now": ({}, 1.0, [0, 35], 0.0),                                                    # 기어 1.67배 로봇 (시뮬 기본 모형, 회전 손실 1.5)
    "167caster": ({"yaw_tau_s": 0.038, "yaw_tau_dn_s": 0.03}, 0.8336, [0, 35], 0.0),         # 그 로봇에 볼캐스터 가정 (손실 1.25)
}
DEF = dict(SPEED=60, KP=2.0, DAMP=0.15, RECOVER=70)
LINES = {"SPEED": "SPEED = 60 ", "KP": "KP = 2.0 ", "DAMP": "DAMP = 0.15 ", "RECOVER": "RECOVER = 70 "}


def subs(p):
    out = []
    for k, old in LINES.items():
        if k in p and p[k] != DEF[k]:
            out.append([old, "%s = %s " % (k, p[k])])
    return out


def one(job):
    c, track, k, limit = job
    over, wmul, cmdlag, lagadd = MODELS[c["model"]]
    base = EV.base_profile("spike_3s_geo2", 170)
    base = dict(base, sensor_ports=["A", "C", "B"], **over)   # 학생용 SPIKE robot.py의 배선: 좌 A · 우 C · 가운데 B
    a = dict(noise=[0.3, 2.0], lag=[3, 8], cmdlag=cmdlag, imulag=[0, 20], weff=[1.4, 1.6], wob=[0.005, 0.035])
    p, off = EV.world(base, k, a)
    p = dict(p, w_eff_scale=p["w_eff_scale"] * wmul, cmd_lag_ms=p.get("cmd_lag_ms", 0) + lagadd)
    tr = core.make_track(track, p["line_width_mm"])
    sim = lfb.Sim2(p, tr, start_lateral_mm=off, time_limit_s=limit, seed=k)
    sim.LOST_MM = 450
    core.SIM = sim
    REC = []
    sys.modules.pop("robot", None)
    import robot as body
    body.RAW_MODE = False
    body.SIM_VALUE = [v for wb in zip(base["sensor_white"], base["sensor_black"]) for v in wb]
    osense = body.Robot.sense

    def sense(self):
        r = osense(self)
        REC.append((core.SIM.t, 1 if self.line else 0, self.pos, math.degrees(getattr(core.SIM, "_w_true", 0.0))))
        return r

    body.Robot.sense = sense
    src = c.get("src") or open(os.path.join(ROOT, c["path"]), encoding="utf-8").read()
    for x, y in c.get("subs", []):
        assert x in src, (c["path"], x)
        src = src.replace(x, y)
    err = None
    with contextlib.redirect_stdout(io.StringIO()):
        try:
            exec(compile(src, c["name"], "exec"), {"__name__": "__main__"})
        except (core.SimDone, SystemExit):
            pass
        except Exception as e:
            err = repr(e)
    body.Robot.sense = osense
    r = sim.result or {}
    res = {"name": c["name"], "track": track, "k": k, "reason": err or r.get("reason"), "time": float("nan"), "prog": 0.0}
    P = np.array(sim.ps, float)
    Rr = np.array(REC, float)
    t0, t1 = None, None
    if track.startswith("big"):
        if len(P) > 50:
            L = tr.loop_len
            s = np.maximum.accumulate(P[:, 1]); t = P[:, 0]
            res["prog"] = float((s[-1] - lfb.RUNUP) / L)
            if s[-1] >= lfb.RUNUP + L:
                i0 = int(np.searchsorted(s, lfb.RUNUP)); i1 = min(int(np.searchsorted(s, lfb.RUNUP + L)), len(t) - 1)
                t0, t1 = t[i0], t[i1]
                res["time"] = float(t1 - t0)
    else:
        res["prog"] = float(r.get("progress_mm", 0.0) / max(1.0, r.get("track_mm", 1.0)))
        if r.get("reason") == "finish":
            res["time"] = float(r.get("time_s"))
            t0, t1 = 0.3, float(r.get("time_s"))
    if t0 is not None and len(Rr) > 50:
        m = (Rr[:, 0] >= t0) & (Rr[:, 0] <= t1)
        q = Rr[m]
        T = max(1e-6, q[-1, 0] - q[0, 0])
        dt = np.gradient(q[:, 0])
        res["lost"] = float((dt * (q[:, 1] < 0.5)).sum() / T)                 # 라인을 놓친 시간 비율
        res["nlost"] = float(np.sum((q[1:, 1] < 0.5) & (q[:-1, 1] > 0.5)) / T)   # 초당 놓친 횟수
        # 라인이 센서 밑에서 좌우로 넘어간 횟수 (±5mm 넘게 반대쪽으로): 초당
        sgn, flips = 0, 0
        for v, vis in zip(q[:, 2], q[:, 1]):
            if vis < 0.5:
                continue
            if v > 5 and sgn <= 0:
                flips += 1 if sgn < 0 else 0; sgn = 1
            elif v < -5 and sgn >= 0:
                flips += 1 if sgn > 0 else 0; sgn = -1
        res["flips"] = flips / T
        # 몸이 좌우로 흔들린 횟수: 회전 속도가 ±80°/s 넘게 반대쪽으로 바뀐 횟수 (초당)
        sgn, rev = 0, 0
        for w in q[:, 3]:
            if w > 80 and sgn <= 0:
                rev += 1 if sgn < 0 else 0; sgn = 1
            elif w < -80 and sgn >= 0:
                rev += 1 if sgn > 0 else 0; sgn = -1
        res["rev"] = rev / T
        res["wrms"] = float(np.sqrt((dt * q[:, 3] ** 2).sum() / T))
        vis = q[:, 1] > 0.5
        res["prms"] = float(np.sqrt(np.mean(q[vis, 2] ** 2))) if vis.any() else float("nan")
    return res


def summarize(rows):
    fin = [r for r in rows if r["time"] == r["time"]]
    f = lambda k: float(np.mean([r[k] for r in fin])) if fin else float("nan")
    ts = sorted(r["time"] for r in fin)
    return dict(fin=len(fin), n=len(rows), med=ts[len(ts) // 2] if ts else float("nan"), lost=f("lost") if fin else float("nan"),
                nlost=f("nlost"), flips=f("flips"), rev=f("rev"), wrms=f("wrms"), prms=f("prms"))


def run(cases, tracks, ks, pool=None):
    jobs = [(c, tr, k, lim) for c in cases for tr, lim in tracks for k in ks]
    own = pool is None
    pool = pool or mp.Pool(max(1, os.cpu_count() - 1))
    res = pool.map(one, jobs, chunksize=1)
    if own:
        pool.close()
    out = {}
    for c in cases:
        for tr, _ in tracks:
            out[(c["name"], tr)] = summarize([r for r in res if r["name"] == c["name"] and r["track"] == tr])
    return out


def mk(name, model, p, path="student/main.py", extra=None):
    return {"name": name, "model": model, "path": path, "subs": subs(p) + (extra or [])}


def show(out, cases, tracks):
    for tr, _ in tracks:
        print("트랙", tr)
        for c in cases:
            s = out[(c["name"], tr)]
            print("  %-44s 완주 %2d/%2d  %6.2f초 | 놓친 시간 %4.0f%%  놓침 %4.1f회/초 | 라인 좌우 넘김 %4.1f회/초  몸 흔들림 %4.1f회/초  회전 %4.0f°/s" % (
                c["name"], s["fin"], s["n"], s["med"], 100 * s["lost"], s["nlost"], s["flips"], s["rev"], s["wrms"]))


CROSS = [["            steer = KP * robot.pos - DAMP * robot.turn\n",
          "            steer = KP * robot.pos - DAMP * robot.turn\n            if robot.L < 40 and robot.R < 40:\n                steer = 0\n"]]

if __name__ == "__main__":
    spec = eval(open(sys.argv[1], encoding="utf-8").read())
    models = sys.argv[2].split(",")
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 16
    which = sys.argv[4] if len(sys.argv) > 4 else "small"
    k0 = int(sys.argv[5]) if len(sys.argv) > 5 else 100
    if which == "small":
        tracks = (("main", 40.0), ("hard", 40.0), ("rightangle", 20.0))
        cases = [mk("%s · %s" % (nm, m), m, p) for m in models for nm, p in spec]
    else:
        tracks = (("big", 45.0),)
        cases = [mk("%s · %s" % (nm, m), m, p, extra=CROSS) for m in models for nm, p in spec]
    show(run(cases, tracks, list(range(k0, k0 + n))), cases, tracks)
