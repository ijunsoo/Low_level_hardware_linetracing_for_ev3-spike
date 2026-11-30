# 라인(LF) 완성판을 큰 트랙 등에서 스텝별로 기록해, 구간별 '앞으로 가는 힘'과 손실 몫(강제 회전·P·곡선 게인·자이로)을 나눠 봄
#   python3 sim/tools/lf_big_detail.py 설정.json [결과.json]      (2026-11-13, 2배 로봇 보정 모형)
#   설정 = {"worlds": N, "tracks": ["big"], "procs": 7, "cases": [{"name", "path", "subs": [[옛,새]], "robot": "2x", "dump": "꼬리표"}]}
import sys, os, json, io, contextlib, math, multiprocessing as mp
ROOT = os.environ.get("V2_ROOT", os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT + "/sim")
import numpy as np, core, eval_lf3 as EV
G2 = {"gear_ratio": 2.0, "motor_tau_s": 0.115, "motor_tau_dn_s": 0.115, "yaw_tau_s": 0.057}
ROBOTS = {"167": ({}, 1.0, 0.0), "2x": (G2, 1.24, 8.0)}
RUNUP, OVER = 2000.0, 400.0
_BIG = {}
def load_big(line_width_mm, name="big"):
    if name not in _BIG:
        d = json.load(open(os.path.join(ROOT, "sim", "viz", "lf_big_track.json")))
        lp = np.array(d["path"], float)
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(lp, axis=0).T))]
        L = float(s[-1])
        t = np.arange(-RUNUP, L + OVER, 2.0)
        path = np.stack([np.interp(t % L, s, lp[:, 0]), np.interp(t % L, s, lp[:, 1])], 1)
        tr = core.Track(path, line_width_mm, stamp_pts=np.array(d["ticks"], float))
        tr.loop_len = L
        _BIG[name] = tr
    return _BIG[name]
_mk = core.make_track
def make_track(name="main", line_width_mm=19.0):
    if name.startswith("big"):
        return load_big(line_width_mm, name)
    return _mk(name, line_width_mm)
core.make_track = make_track
SEG = json.load(open(os.path.join(ROOT, "sim", "viz", "lf_big_segs.json")))     # 큰 트랙의 직선/곡선 구간표

def fin_src(path, subs):
    s = open(path if os.path.isabs(path) else os.path.join(ROOT, path), encoding="utf-8").read()
    s = s.replace("RAW_MODE = True ", "RAW_MODE = False ").replace("AUTO_STOP=True", "AUTO_STOP=False").replace("BB_PRINT=True", "BB_PRINT=False")
    s = s.replace("VALUE=[68, 12, 72, 12, 116, 12]", "VALUE=[34, 6, 22, 3, 21, 3]")
    for a, b in subs:
        assert a in s, a
        s = s.replace(a, b)
    a = "            steer += g\n"
    assert s.count(a) == 1
    s = s.replace(a, a + "            DBG[0] = steer - g; DBG[1] = g; DBG[2] = kp_s; DBG[3] = yr\n")
    a = "        delta = steer - prev_steer"
    assert s.count(a) == 1
    s = s.replace(a, "        DBG[5] = steer\n" + a)
    a = "        steering_dc(steer, power)\n\n\n"
    assert s.count(a) == 1
    rec = ("        STP.append((now, steer, power, error, c_ema, 1 if was_off else 0, 1 if (not pair_white or ahead) else 0, DBG[0], DBG[1], DBG[2], DBG[3], DBG[5],"
           " 1 if brk_on else 0, 1 if ra_on else 0, bank_st, SIMREF.t, float(SIMREF.track.s[SIMREF._pi]), SIMREF.x, SIMREF.y, SIMREF.h))\n")
    return s.replace(a, rec + a)

def wheels(R):
    st = np.clip(R[:, 1], -100, 100); pw = R[:, 2]
    L = np.where(st < 0, pw * (1 + st / 50.0), pw); Rr = np.where(st < 0, pw, pw * (1 - st / 50.0))
    brk = R[:, 12] > 0
    L = np.where(brk, -100.0, L); Rr = np.where(brk, -100.0, Rr)
    return L, Rr

def shares(R, m, kp_base, curve_yaw):
    """m = 고른 스텝. 반환: 앞힘, |조향| 평균, 부호 바뀜/초, 손실 몫(강제 회전·잠깐 유지·P 기본·P 곡선게인 추가·자이로·변화제한·브레이크), 강제 회전 시간, 곡선게인 평균"""
    dt = np.gradient(R[:, 15]); T = float(dt[m].sum())
    if T <= 0: return None
    w = dt * m / T
    L, Rr = wheels(R)
    fwd = float((w * (L + Rr) / 200.0).sum())
    st = np.clip(R[:, 1], -100, 100); raw = np.clip(R[:, 11], -100, 100)
    brk = R[:, 12] > 0; off = (R[:, 5] > 0) & ~brk; vis = (R[:, 6] > 0) & ~brk; gap = ~off & ~vis & ~brk
    sg = np.sign(raw)
    P = R[:, 7]; G = R[:, 8]; kp = np.maximum(R[:, 9], 1.0)
    Pb = P * kp_base / kp
    out = {
        "fwd": fwd, "abs": float((w * np.abs(st)).sum()),
        "forced": float((w * off * np.abs(st)).sum()), "gap": float((w * gap * np.abs(st)).sum()),
        "p_base": float((w * vis * Pb * sg).sum()), "p_curve": float((w * vis * (P - Pb) * sg).sum()), "gyro": float((w * vis * G * sg).sum()),
        "clampd": float((w * vis * (np.abs(st) - np.abs(raw))).sum()), "brake": float((w * brk * 200.0).sum()),
        "t_forced": float((w * off).sum()), "f_curve": float((w * np.minimum(1.0, np.abs(R[:, 4]) / (curve_yaw * 1000.0))).sum()),
        "t_rev": float((w * ((L < -1) | (Rr < -1))).sum()),
    }
    s2 = np.sign(st); idx = np.nonzero(m & (s2 != 0))[0]
    flips = int(np.sum((s2[idx][1:] != s2[idx][:-1]) & (np.diff(idx) == 1))) if len(idx) > 1 else 0
    out["flips"] = flips / T; out["T"] = T
    return out

def one(job):
    c, track, k, limit = job
    over, wmul, lagadd = ROBOTS[c.get("robot", "2x")]
    over = dict(over, **c.get("over", {}))
    base = EV.base_profile("spike_3s_geo2", c.get("fwd", 170))
    base = dict(base, **over)
    a = dict(noise=[0.3, 2.0], lag=[3, 8], cmdlag=c.get("cmdlag", [0, 35]), imulag=[0, 20], weff=[1.4, 1.6], wob=[0.005, 0.035])
    p, off = EV.world(base, k, a)
    p = dict(p, w_eff_scale=p["w_eff_scale"] * c.get("wmul", wmul), cmd_lag_ms=p.get("cmd_lag_ms", 0) + c.get("lagadd", lagadd))
    p = dict(p, **c.get("force", {}))
    tr = core.make_track(track, p["line_width_mm"])
    sim = core.Sim(p, tr, start_lateral_mm=off, time_limit_s=limit, seed=k)
    sim.LOST_MM = c.get("lost_mm", 450)
    core.SIM = sim
    src = fin_src(c["path"], c.get("subs", []))
    g = {"__name__": "__main__", "STP": [], "DBG": [0] * 8, "SIMREF": sim}
    err = None
    with contextlib.redirect_stdout(io.StringIO()):
        try:
            exec(compile(src, c["name"], "exec"), g)
        except (core.SimDone, SystemExit):
            pass
        except Exception as e:
            err = repr(e)
    r = sim.result or {}
    R = np.array(g["STP"], float) if g["STP"] else np.zeros((0, 20))
    res = {"name": c["name"], "track": track, "k": k, "reason": err or r.get("reason"), "lap": float("nan"), "prog": 0.0}
    if c.get("dump") and len(R):
        np.save("dump_%s_%s_%d.npy" % (c["dump"], track, k), R)                      # 실행한 폴더에 저장
    if len(R) < 100: return res
    # 2배 기어 상수 (GEAR_SET[2]) — 경우마다 바꿨으면 c["curve_yaw"]로
    kp_base = round(c.get("kp", 0.088) * 100000); cy = c.get("curve_yaw", 153)
    t = R[:, 15]; s = np.maximum.accumulate(R[:, 16])
    if track.startswith("big"):
        L = tr.loop_len
        res["prog"] = float((s[-1] - RUNUP) / L)
        if s[-1] < RUNUP + L: return res
        i0, i1 = int(np.searchsorted(s, RUNUP)), int(np.searchsorted(s, RUNUP + L))
        res["lap"] = float(t[min(i1, len(t) - 1)] - t[i0])
        lapm = np.zeros(len(R), bool); lapm[i0:i1] = True
        sa = (s - 170.0 - RUNUP) % L                                   # 바퀴축 위치 (대략)
        strm = np.zeros(len(R), bool); exitm = np.zeros(len(R), bool)
        for a_, b_, cur, ang in SEG:
            if not cur: strm |= (sa >= a_) & (sa < b_)
        strm &= lapm
        sa_un = s - 170.0 - RUNUP
        for a_, b_, cur, ang in SEG:
            if cur and abs(ang) > 170:                                  # 180° 꺾임·8자 고리 뒤 0.5초
                for base_s in (b_, b_ + L):
                    j = int(np.searchsorted(sa_un, base_s))
                    if 0 < j < len(t): exitm |= (t >= t[j]) & (t < t[j] + 0.5)
        exitm &= lapm
        res["str"] = shares(R, strm, kp_base, cy); res["exit"] = shares(R, exitm, kp_base, cy); res["all"] = shares(R, lapm, kp_base, cy)
        j0, j1 = int(np.searchsorted(sa_un, 6110.0)), int(np.searchsorted(sa_un, L))
        if j1 < len(t): res["serp"] = float(t[j1] - t[j0])            # 구불구불 구간(둥근 모서리~꺾임 4개~출발 눈금) 시간
        # 직선에서 '곡선 진입(끝 200mm)'을 뺀 부분의 강제 회전 시간 비율 = 곡선을 나온 뒤 다시 놓친 정도
        relm = np.zeros(len(R), bool)
        for a_, b_, cur, ang in SEG:
            if not cur: relm |= (sa >= a_) & (sa < b_ - 200)
        relm &= lapm; dtt = np.gradient(t)
        res["reloss"] = float((dtt * relm * (R[:, 5] > 0)).sum() / max(1e-9, (dtt * relm).sum()))
    else:
        res["prog"] = float(r.get("progress_mm", 0.0) / max(1.0, r.get("track_mm", 1.0)))
        if r.get("reason") == "finish":
            res["lap"] = float(r.get("time_s", float("nan")))
            _, hd, straight = EV.track(track)
            ia = np.clip(np.searchsorted(tr.s, s - 170.0), 0, len(tr.s) - 1)
            strm = straight[ia] & (t > t[0] + 0.5)
            res["str"] = shares(R, strm, kp_base, cy); res["all"] = shares(R, np.ones(len(R), bool), kp_base, cy)
    return res

def mean_of(rows, part, key):
    v = [r[part][key] for r in rows if r.get(part)]
    return float(np.mean(v)) if v else float("nan")

if __name__ == "__main__":
    cfg = json.load(open(sys.argv[1], encoding="utf-8"))
    jobs = [(c, tr, k, cfg.get("limit", 60.0)) for c in cfg["cases"] for tr in cfg["tracks"] for k in range(cfg["worlds"])]
    with mp.Pool(cfg.get("procs", 7)) as pool:
        res = pool.map(one, jobs, chunksize=1)
    out = {}
    for tr in cfg["tracks"]:
        t0 = core.make_track(tr, 19.0)
        print("== 트랙", tr, "%.2f m" % (getattr(t0, "loop_len", t0.length) / 1000), flush=True)
        for c in cfg["cases"]:
            rows = [r for r in res if r["name"] == c["name"] and r["track"] == tr]
            fin = [r for r in rows if r["lap"] == r["lap"]]
            laps = sorted(r["lap"] for r in fin)
            med = laps[len(laps) // 2] if laps else float("nan")
            bad = sorted(int(100 * r["prog"]) for r in rows if r["lap"] != r["lap"])
            line = "%-34s 완주 %2d/%d 한 바퀴 %5.2f (%.2f~%.2f) | 직선: 앞힘 %2.0f%% |조향| %4.1f 부호바뀜 %4.1f/s 강제회전 %2.0f%%" % (
                c["name"], len(fin), len(rows), med, laps[0] if laps else float("nan"), laps[-1] if laps else float("nan"),
                100 * mean_of(fin, "str", "fwd"), mean_of(fin, "str", "abs"), mean_of(fin, "str", "flips"), 100 * mean_of(fin, "str", "t_forced"))
            if tr.startswith("big"):
                line += " | 꺾임 뒤 0.5초: 앞힘 %2.0f%% 강제 %2.0f%%" % (100 * mean_of(fin, "exit", "fwd"), 100 * mean_of(fin, "exit", "t_forced"))
            line += " | 못 간 판 %s" % bad[:8]
            print(line, flush=True)
            out[c["name"] + "|" + tr] = {"lap": med, "fin": len(fin), "n": len(rows), "laps": laps, "bad": bad, "by_k": {str(r["k"]): r["lap"] for r in fin}, "serp": {str(r["k"]): r.get("serp") for r in fin},
                                         "reloss": float(np.mean([r["reloss"] for r in fin if "reloss" in r])) if any("reloss" in r for r in fin) else None,
                                         **{part: {key: mean_of(fin, part, key) for key in ("fwd", "abs", "flips", "forced", "gap", "p_base", "p_curve", "gyro", "clampd", "brake", "t_forced", "f_curve", "t_rev", "T")} for part in ("str", "exit", "all")}}
    if len(sys.argv) > 2:
        json.dump(out, open(sys.argv[2], "w"), ensure_ascii=False, indent=1)
