"""정밀 모드(3D): 여러 월드로 달린 결과를 범위로 묶는다."""
import numpy as np


def summarize(results, key="time_s"):
    """결과(dict: reason, time_s, progress_mm …)들 → 완주 수, 완주한 판의 시간 범위(10·50·90%), 못 간 판이 멈춘 자리.
    key 는 시간으로 볼 칸 (한 바퀴 시간을 따로 잰 경우 그 칸 이름)."""
    fin = np.array(sorted(float(r[key]) for r in results if r.get("reason") == "finish" and r.get(key) is not None))
    out = dict(n=len(results), finished=int(len(fin)))
    if len(fin):
        p10, p50, p90 = (float(x) for x in np.percentile(fin, [10, 50, 90]))
        out["time"] = dict(p10=p10, p50=p50, p90=p90, min=float(fin[0]), max=float(fin[-1]))
    out["stopped"] = sorted(({"reason": r.get("reason"), "progress_mm": float(r.get("progress_mm") or 0.0)}
                             for r in results if r.get("reason") != "finish"), key=lambda s: s["progress_mm"])
    return out


def text(s, unit="s"):
    """summarize() 결과를 한 줄 글로."""
    line = "finished %d/%d" % (s["finished"], s["n"])
    if "time" in s:
        t = s["time"]
        line += " · time %.2f–%.2f %s (10–90%% of the worlds that finished; median %.2f, all %.2f–%.2f)" % (
            t["p10"], t["p90"], unit, t["p50"], t["min"], t["max"])
    if s["stopped"]:
        line += " · stopped at " + ", ".join("%.0f mm (%s)" % (x["progress_mm"], x["reason"]) for x in s["stopped"][:8])
        if len(s["stopped"]) > 8:
            line += " …"
    return line
