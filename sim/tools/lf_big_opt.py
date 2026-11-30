# 라인(LF) 완성판 상수 자동 탐색 (진화 전략, 큰 트랙): python3 sim/tools/lf_big_opt.py 꼬리표 윤거mm 세대수 [시작값.json]
#  점수 = 판마다 (완주면 한 바퀴 시간, 못 가면 20 + 6×(못 간 비율))의 평균 + 0.01 × 직선 조향 크기  (표준 지연 10판 + 실기 지연 10판, 같은 판 반복 사용)
import sys, os, json, math, time, multiprocessing as mp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lf_big_detail as R, lf_big_mk as M
TAG, WIDTH, GENS = sys.argv[1], float(sys.argv[2]), int(sys.argv[3])
SPEC = [  # 이름, 최소, 최대, 로그?, 정수?
    ("KP", 0.02, 0.2, 1, 0), ("KP2", 0.06, 0.6, 1, 0), ("KG", 40, 320, 1, 1), ("KG2", 40, 320, 1, 1), ("G_CLAMP", 25, 100, 0, 1), ("CURVE_YAW", 70, 320, 1, 1),
    ("CURVE_TAU", 40, 300, 1, 1), ("ST_BANK", 60, 95, 0, 1), ("ST_BANK_STR", 70, 100, 0, 1), ("RA_YAW", 150, 600, 1, 1), ("MSD", 30, 200, 1, 1), ("STR_YAW", 20, 90, 0, 1)]
def to_x(p):
    x = []
    for n, lo, hi, lg, it in SPEC:
        v = p[n]; x.append((math.log(v / lo) / math.log(hi / lo)) if lg else (v - lo) / (hi - lo))
    return np.array(x)
def to_p(x):
    p = {}
    for (n, lo, hi, lg, it), u in zip(SPEC, np.clip(x, 0, 1)):
        v = lo * (hi / lo) ** u if lg else lo + (hi - lo) * u
        p[n] = int(round(v)) if it else round(float(v), 4)
    return p
def case(p, name, cmdlag=None):
    c = M.case(name, over=({"axle_track_mm": WIDTH} if abs(WIDTH - 205) > 0.5 else None), cmdlag=cmdlag,
               KP=p["KP"], KP2=p["KP2"], KG=p["KG"], KG2=p["KG2"], G_CLAMP=p["G_CLAMP"], CURVE_YAW=p["CURVE_YAW"], STR_YAW=p["STR_YAW"], MSD=p["MSD"],
               ST_BANK=p["ST_BANK"], ST_BANK_STR=p["ST_BANK_STR"], RA_YAW=p["RA_YAW"], consts={"CURVE_TAU_MS": (119, p["CURVE_TAU"])})
    return c
NW = 10
def jobs_for(i, p):
    return [(case(p, "c%d" % i), "big", k, 60.0) for k in range(NW)] + [(case(p, "c%dL" % i, [22, 36]), "big", k, 60.0) for k in range(NW)]
def score(rows):
    T = []; ab = []
    for r in rows:
        if r["lap"] == r["lap"]:
            T.append(r["lap"]);
            if r.get("str"): ab.append(r["str"]["abs"])
        else: T.append(20.0 + 6.0 * (1.0 - max(0.0, min(1.0, r["prog"]))))
    fin = sum(1 for r in rows if r["lap"] == r["lap"])
    return float(np.mean(T)) + 0.01 * (float(np.mean(ab)) if ab else 60.0), fin, float(np.median([r["lap"] for r in rows if r["lap"] == r["lap"]])) if fin else float("nan")
if __name__ == "__main__":
    start = json.load(open(sys.argv[4])) if len(sys.argv) > 4 else dict(KP=0.088, KP2=0.27, KG=209, KG2=216, G_CLAMP=71, CURVE_YAW=153, CURVE_TAU=119, ST_BANK=80, ST_BANK_STR=100, RA_YAW=300, MSD=79, STR_YAW=40)
    rng = np.random.default_rng(7); mean = to_x(start); sig = 0.12; LAM, MU = 12, 4
    w = np.log(MU + 0.5) - np.log(np.arange(1, MU + 1)); w /= w.sum()
    best = None; log = []
    pool = mp.Pool(9)
    for g in range(GENS):
        t0 = time.time()
        X = [mean.copy()] + [np.clip(mean + sig * rng.standard_normal(len(SPEC)), 0, 1) for _ in range(LAM - 1)]
        if best is not None: X[1] = best[1].copy()
        P = [to_p(x) for x in X]
        jobs = [j for i, p in enumerate(P) for j in jobs_for(i, p)]
        res = pool.map(R.one, jobs, chunksize=1)
        sc = []
        for i in range(LAM):
            rows = [r for r in res if r["name"] in ("c%d" % i, "c%dL" % i)]
            sc.append(score(rows))
        order = np.argsort([s[0] for s in sc])
        if best is None or sc[order[0]][0] < best[0]: best = (sc[order[0]][0], X[order[0]].copy(), P[order[0]], sc[order[0]])
        mean = sum(wi * X[j] for wi, j in zip(w, order[:MU])); sig *= 0.93
        log.append({"gen": g, "best": best[2], "best_score": best[0], "gen_scores": [list(sc[j]) for j in order], "mean": to_p(mean)})
        json.dump(log, open("lf_big_opt_%s.json" % TAG, "w"), ensure_ascii=False, indent=1)   # 실행한 폴더에 진행 기록
        print("세대 %2d (%.0f초): 이번 세대 최고 %.2f (완주 %d/20, 중앙 %.2f) · 평균점 %.2f (완주 %d/20) · 지금까지 최고 %.2f %s" % (g, time.time() - t0, sc[order[0]][0], sc[order[0]][1], sc[order[0]][2], sc[0][0], sc[0][1], best[0], best[2]), flush=True)
