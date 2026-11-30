# 라인(LF) 완성판 후보들을 많은 판(표준 지연 + 실기 수준 지연)으로 검증: python3 sim/tools/lf_big_val.py 설정.json  (설정 = {"worlds": N, "tracks": [...], "cands": [{"name", "width", "params" 또는 "path"}]})
import sys, os, json, subprocess
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import lf_big_mk as M
cfg = json.load(open(sys.argv[1])); cs = []
for c in cfg["cands"]:
    for lag, tag in ((None, ""), ([22, 36], " [실기 지연]")):
        over = {"axle_track_mm": float(c["width"])} if abs(c.get("width", 205) - 205) > 0.5 else None
        if "path" in c:
            d = {"name": c["name"] + tag, "path": c["path"], "robot": "2x", "subs": [], "kp": c.get("kp", 0.088), "curve_yaw": c.get("curve_yaw", 153)}
            if over: d["over"] = over
            if lag: d["cmdlag"] = lag
        else:
            p = c["params"]
            d = M.case(c["name"] + tag, over=over, cmdlag=lag, KP=p["KP"], KP2=p["KP2"], KG=p["KG"], KG2=p["KG2"], G_CLAMP=p["G_CLAMP"], CURVE_YAW=p["CURVE_YAW"], STR_YAW=p["STR_YAW"], MSD=p["MSD"],
                       ST_BANK=p["ST_BANK"], ST_BANK_STR=p["ST_BANK_STR"], RA_YAW=p["RA_YAW"], consts={"CURVE_TAU_MS": (119, p["CURVE_TAU"])} if p.get("CURVE_TAU", 119) != 119 else None)
        cs.append(d)
run = {"worlds": cfg["worlds"], "tracks": cfg["tracks"], "procs": cfg.get("procs", 9), "cases": cs}
tmp = sys.argv[1].replace(".json", "_run.json"); json.dump(run, open(tmp, "w"), ensure_ascii=False)
env = dict(os.environ)
subprocess.run([sys.executable, os.path.join(HERE, "lf_big_detail.py"), tmp, sys.argv[1].replace(".json", "_out.json")], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
o = json.load(open(sys.argv[1].replace(".json", "_out.json")))
import numpy as np
for tr in cfg["tracks"]:
    print("== 트랙", tr)
    for k, v in o.items():
        if not k.endswith("|" + tr): continue
        laps = v["laps"]; n = v["n"]
        pen = [x for x in laps] + [20 + 6 * (1 - b / 100.0) for b in v["bad"]]
        print("%-46s 완주 %2d/%d · 중앙값 %5.2f초 · 빠른 4분의 1 %5.2f초 · 벌점 포함 평균 %5.2f | 직선 앞힘 %2.0f%% 조향 %4.1f 부호바뀜 %4.1f/s" % (
            k.split("|")[0][:46], v["fin"], n, v["lap"], float(np.percentile(laps, 25)) if laps else float("nan"), float(np.mean(pen)), 100 * v["str"]["fwd"], v["str"]["abs"], v["str"]["flips"]))
