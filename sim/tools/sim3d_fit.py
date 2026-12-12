#!/usr/bin/env python3
"""정밀 모드(3D): 실기 블랙박스로 '모르는 값'을 좁히고, 예측 범위를 실기 기록으로 보정한다.

  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_fit.py                    날짜 교차 검증 + 전체 맞춤 (약 13분) → sim/sim3d/data/spike_2x_fit.json
  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_fit.py --plot 그림.png     위와 같고, 교차 검증 그림도 저장
  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_fit.py --report           저장된 맞춤으로 기록을 다시 재생해 표만 (약 1분)
  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_fit.py --report --log bb_파일.txt:0   처음 보는 기록 하나를 저장된 맞춤으로 예측 (블라인드 시험)

방법 (sim3d_replay.py 의 재생을 그대로 쓴다. 비교하는 기록과 ±4°/s 여유도 같다)
  1. 모르는 값을 둘로 나눈다.
       로봇 고유 값 — 무게·모터·유격처럼 날이 바뀌어도 같은 것. 모든 판이 같은 값을 쓴다.
       그날 조건   — 타이어·앞바퀴 마찰, 배터리 전압. 판마다 따로 둔다.
  2. 실기 요와의 차이(RMS)가 작은 값 묶음을 찾는다 (넓게 뽑고, 잘 맞는 쪽으로 좁혀 다시 뽑기를 되풀이).
  3. 가장 잘 맞는 것의 (1 + eps)배 안에 든 묶음들에서 로봇 고유 값을 고르게 200개 고른다.
     새 판을 예측할 때 그날 조건은 모르므로 넓은 범위에서 뽑아 붙인다 → 월드 200개.
  4. 예측 범위 = 월드들의 분위 범위를 시각으로 ±δ ms, 값으로 ±c 만큼 넓힌 것.
     δ(급한 변화에서 시각이 어긋나는 몫)와 c(모형이 못 잡는 오차)는 '맞춘 기록'의 목표 포함률(90·97·99%)을 채우면서
     평균 폭이 가장 좁게 되도록 고른다. 그리고 맞추지 않은 다른 날짜의 기록에서 포함률을 센다(교차 검증).

모터 각도가 있는 기록(dist/spike_final_2x_v6m_abc.py, 기록 한 줄 12바이트)을 --report --log 로 주면 모터 속도 비교 표도 낸다:
  바퀴가 실제로 돈 속도와 모형의 바퀴 속도, 제자리 회전마다 들어갈 때의 속도와 끝의 회전·바퀴 속도 → 모형이 틀린 곳이 모터 쪽인지 바닥 쪽인지.

주의: 모형의 구조와 값의 범위는 다섯 판을 모두 보면서 정했다. 교차 검증은 '값'과 '범위 보정'만 다른 날 것으로 한 것이다.
     완전히 처음 보는 기록으로 확인하려면 --report --log 를 쓴다.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import sim3d_replay as P       # noqa: E402
from sim3d import robot as R   # noqa: E402
from sim3d.robot import lhs, make_worlds   # noqa: E402,F401  (달리는 쪽 sim/sim3d 도 같은 월드를 쓰도록 거기에 둠)

DATA = R.DATA
OUT = os.path.join(DATA, "spike_2x_fit.json")
# 넓은 2배 로봇이 제대로 달린 판 (파일, 몇 번째 판, 날짜). 10-31 final 은 로봇이 막혀 있던 판이라 뺐다
BLOCKS = [("bb_2026-10-31_2x_6s.txt", 0, "10-31"), ("bb_2026-10-31_2x_const.txt", 0, "10-31"),
          ("bb_2026-11-14_2x_v4abc_runs.txt", 0, "11-14"), ("bb_2026-11-14_2x_v4abc_runs.txt", 1, "11-14"),
          ("bb_2026-11-14_v6_spike_and_ev3_runs.txt", 0, "11-14")]
TOL = 4.0                      # 자이로 기록 한 칸(8°/s)의 반
EPS = 0.06                     # 가장 잘 맞는 것보다 RMS 가 6% 큰 것까지 받아들임
N_WORLDS = 200
TARGETS = (0.90, 0.97, 0.99)
BAND_Q = (5, 15, 25)           # 월드들의 몇 % 지점을 범위의 바탕으로 쓸지 (5 = 가운데 90%)
BAND_DELTA = (0, 4, 8)         # 시각 여유 (ms)


# ---------------------------------------------------------------------------------------------------- 재생
def sim_block(spec, worlds, blk, nthread):
    """한 판을 모든 월드에서 재생 → [월드, 기록] 예측 요(°/s)."""
    import mujoco
    models = [mujoco.MjModel.from_xml_string(R.build_xml(spec, w, P.DT)) for w in worlds]
    return P.replay(models, worlds, blk, nthread)[0].astype(np.float32)


def sim_block_motor(spec, worlds, blk, nthread):
    """sim_block 과 같고 모터 각도와 앞 속도도 → 요 [월드, 기록] · 모터 각도 [월드, 기록, 2] (°, 첫 기록 = 0) · 앞 속도 [월드, 기록] (m/s)."""
    import mujoco
    models = [mujoco.MjModel.from_xml_string(R.build_xml(spec, w, P.DT)) for w in worlds]
    yaw, mot, vx = P.replay_motor(models, worlds, blk, nthread, spec["geometry"]["gear"])
    return yaw.astype(np.float32), mot, vx


# ---------------------------------------------------------------------------------------------------- 값 찾기
def search(spec, blks, cal, nthread, n0=1000, n=700, rounds=8, elite=0.12, seed=0, log=print):
    """cal 판들에 함께 맞는 값 묶음 찾기. 묶음 = [로봇 고유 값 | 판 cal[0] 의 조건 | 판 cal[1] 의 조건 | ...] (0~1 좌표).
    → 모든 평가의 좌표 U 와 판별 제곱 오차 합 SE (나중에 받아들일 묶음을 고르는 데 씀)."""
    fit = spec["fit"]
    ck = list(fit["condition"])
    rk = [k for k in fit["range"] if k not in ck]
    dR, dC = len(rk), len(ck)
    D = dR + dC * len(cal)
    lo = np.array([fit["range"][k][0] for k in rk] + [fit["range"][k][0] for k in ck] * len(cal), float)
    hi = np.array([fit["range"][k][1] for k in rk] + [fit["range"][k][1] for k in ck] * len(cal), float)
    rng = np.random.default_rng(seed)
    U, allU, allSE = lhs(rng, n0, D), [], []
    nrec = np.array([int(blks[b]["use"].sum()) for b in cal])
    for r in range(rounds + 1):
        t0 = time.time()
        X = lo + U * (hi - lo)
        se = np.zeros((len(U), len(cal)))
        for ci, b in enumerate(cal):
            worlds = [{**dict(zip(rk, map(float, x[:dR]))), **dict(zip(ck, map(float, x[dR + ci * dC:dR + (ci + 1) * dC])))} for x in X]
            u = blks[b]["use"]
            se[:, ci] = ((sim_block(spec, worlds, blks[b], nthread)[:, u] - blks[b]["yaw"][u]) ** 2).sum(1)
        allU.append(U); allSE.append(se)
        Ua, SEa = np.concatenate(allU), np.concatenate(allSE)
        score = np.sqrt(SEa.sum(1) / nrec.sum())
        order = np.argsort(score)
        ne = max(int(len(U) * elite), D + 8)
        E = Ua[order[:ne]]
        log("    %d번째: 묶음 %d개 %.0f초 · 지금까지 가장 작은 차이 %.2f °/s" % (r, len(U), time.time() - t0, score[order[0]]))
        if r == rounds:
            break
        U = np.clip(rng.multivariate_normal(E.mean(0), np.cov(E.T) * 1.3 + np.eye(D) * 0.02 ** 2, size=n), 0, 1)
    return dict(rk=rk, ck=ck, cal=list(cal), lo=lo, hi=hi, U=Ua, SE=SEa, nrec=nrec, score=score)


def thin(U, n, seed=0):
    """서로 가장 먼 것부터 n개 (받아들인 묶음을 고르게 대표)."""
    if len(U) <= n:
        return np.arange(len(U))
    pick = [int(np.random.default_rng(seed).integers(len(U)))]
    d = np.linalg.norm(U - U[pick[0]], axis=1)
    for _ in range(n - 1):
        j = int(np.argmax(d))
        pick.append(j)
        d = np.minimum(d, np.linalg.norm(U - U[j], axis=1))
    return np.array(pick)


def accepted_robot(res, eps=EPS, n=N_WORLDS):
    """받아들인 묶음의 로봇 고유 값 n개 [n, 로봇 값 수] (실제 단위)와 받아들인 수."""
    ok = np.where(res["score"] <= res["score"].min() * (1 + eps))[0]
    dR = len(res["rk"])
    Ur = res["U"][ok][:, :dR]
    return res["lo"][:dR] + Ur[thin(Ur, n)] * (res["hi"][:dR] - res["lo"][:dR]), len(ok)


def best_world(res):
    """가장 잘 맞는 묶음: 로봇 고유 값과 판별 조건·RMS."""
    j = int(np.argmin(res["score"]))
    X = res["lo"] + res["U"][j] * (res["hi"] - res["lo"])
    dR, dC = len(res["rk"]), len(res["ck"])
    return dict(rms=float(res["score"][j]), robot=dict(zip(res["rk"], map(float, X[:dR]))),
                blocks=[dict(block=int(b), rms=float(np.sqrt(res["SE"][j, ci] / res["nrec"][ci])), **dict(zip(res["ck"], map(float, X[dR + ci * dC:dR + (ci + 1) * dC]))))
                        for ci, b in enumerate(res["cal"])])


# ---------------------------------------------------------------------------------------------------- 예측 범위
def raw_cover(preds, blks, which):
    """예전(0단계)과 같은 정의: 월드들의 가운데 90% 범위·최소~최대 범위 안에 든 실기 기록의 비율과 범위 폭(중앙값)."""
    y = np.concatenate([blks[b]["yaw"][blks[b]["use"]] for b in which])
    p = np.concatenate([preds[b][:, blks[b]["use"]] for b in which], 1)
    lo, hi, p5, p50, p95 = p.min(0), p.max(0), np.percentile(p, 5, 0), np.median(p, 0), np.percentile(p, 95, 0)
    return dict(records=int(len(y)), cover_90=float(np.mean((y >= p5 - TOL) & (y <= p95 + TOL))), width_90=float(np.median(p95 - p5)),
                cover_full=float(np.mean((y >= lo - TOL) & (y <= hi + TOL))), width_full=float(np.median(hi - lo)),
                rms_median=float(np.sqrt(np.mean((p50 - y) ** 2))),
                abs_err=[float(x) for x in np.percentile(np.abs(p50 - y), [50, 90, 97, 99])])


def band_of(pred, t, q, delta_ms, c):
    """한 판의 예측 범위 (아래, 위): 월드들의 q~(100−q)% 범위를 앞뒤 delta_ms 로 넓히고 ±c."""
    lo, hi = np.percentile(pred, q, 0), np.percentile(pred, 100 - q, 0)
    if delta_ms > 0:
        d = delta_ms / 1000.0 + 1e-9
        j0, j1 = np.searchsorted(t, t - d, "left"), np.searchsorted(t, t + d, "right")
        lo, hi = np.array([lo[a:b].min() for a, b in zip(j0, j1)]), np.array([hi[a:b].max() for a, b in zip(j0, j1)])
    return lo - c, hi + c


def _stack(preds, blks, which, q, delta):
    Y, LO, HI = [], [], []
    for b in which:
        lo, hi = band_of(preds[b], blks[b]["t"], q, delta, 0.0)
        u = blks[b]["use"]
        Y.append(blks[b]["yaw"][u]); LO.append(lo[u]); HI.append(hi[u])
    return np.concatenate(Y), np.concatenate(LO), np.concatenate(HI)


def calibrate(preds, blks, cal, target):
    """맞춘 판에서 목표 포함률을 채우는 (q, δ, c) 가운데 평균 폭이 가장 좁은 것."""
    best = None
    for q in BAND_Q:
        for dl in BAND_DELTA:
            y, lo, hi = _stack(preds, blks, cal, q, dl)
            c = float(np.quantile(np.maximum(np.maximum(lo - TOL - y, y - hi - TOL), 0.0), target))
            w = float(np.mean(hi - lo) + 2 * c)
            if best is None or w < best["width"]:
                best = dict(q=q, delta=dl, c=c, width=w)
    return best


def band_cover(preds, blks, which, band):
    y, lo, hi = _stack(preds, blks, which, band["q"], band["delta"])
    c = band["c"]
    return dict(cover=float(np.mean((y >= lo - c - TOL) & (y <= hi + c + TOL))), width=float(np.mean(hi - lo) + 2 * c), records=int(len(y)))


# ---------------------------------------------------------------------------------------------------- 실행
def load_blocks(items=BLOCKS):
    out = []
    for f, k, day in items:
        b = P.load(f, k, None)
        b["day"] = day
        out.append(b)
    return out


def run_split(spec, blks, cal, test, nthread, seed, label, budget=(1000, 700, 8)):
    """cal 판으로 값을 찾고 범위를 보정 → test 판(있으면)에서 확인. → (요약, 모든 판의 예측, 범위 설정, 로봇 값)."""
    print("\n== %s" % label, flush=True)
    res = search(spec, blks, cal, nthread, n0=budget[0], n=budget[1], rounds=budget[2], seed=seed)
    robot, nacc = accepted_robot(res)
    worlds = make_worlds(spec, res["rk"], robot)
    preds = {b: sim_block(spec, worlds, blks[b], nthread) for b in range(len(blks))}
    bw = best_world(res)
    out = dict(fit_blocks=[blks[b]["name"] for b in cal], test_blocks=[blks[b]["name"] for b in test], best_rms=bw["rms"], accepted=int(nacc),
               evaluated=int(len(res["score"])), raw_fit=raw_cover(preds, blks, cal), bands={})
    print("   가장 잘 맞는 값 묶음: 차이 %.1f °/s (판별 %s) · 받아들인 묶음 %d개 / %d" % (
        bw["rms"], ", ".join("%.0f" % x["rms"] for x in bw["blocks"]), nacc, len(res["score"])))
    r = out["raw_fit"]
    print("   월드 %d개 그대로(예전 정의) 맞춘 판: 가운데 90%% 범위 안 %.1f%% (폭 %.0f) · 최소~최대 안 %.1f%% (폭 %.0f)" % (
        len(worlds), 100 * r["cover_90"], r["width_90"], 100 * r["cover_full"], r["width_full"]))
    if test:
        r = out["raw_test"] = raw_cover(preds, blks, test)
        out["raw_test_blocks"] = {blks[b]["name"]: raw_cover(preds, blks, [b]) for b in test}
        print("                             다른 날 판: 가운데 90%% 범위 안 %.1f%% (폭 %.0f) · 최소~최대 안 %.1f%% (폭 %.0f) · 중앙값 예측의 차이 RMS %.1f, 절대 차이 50/90/97/99%% 지점 %s" % (
            100 * r["cover_90"], r["width_90"], 100 * r["cover_full"], r["width_full"], r["rms_median"], "/".join("%.0f" % x for x in r["abs_err"])))
    bands = {}
    for tg in TARGETS:
        bd = calibrate(preds, blks, cal, tg)
        row = dict(bd, fit=band_cover(preds, blks, cal, bd))
        line = "   목표 %.0f%% 범위 (월드의 %d~%d%% 범위, 시각 ±%d ms, 값 ±%.0f): 맞춘 판 %.1f%% · 평균 폭 %.0f" % (
            tg * 100, bd["q"], 100 - bd["q"], bd["delta"], bd["c"], 100 * row["fit"]["cover"], row["fit"]["width"])
        if test:
            row["test"] = band_cover(preds, blks, test, bd)
            row["test_blocks"] = {blks[b]["name"]: band_cover(preds, blks, [b], bd) for b in test}
            line += " → 다른 날 판 %.1f%% · 평균 폭 %.0f (%s)" % (100 * row["test"]["cover"], row["test"]["width"],
                                                         ", ".join("%s %.0f%%" % (k.split("_", 1)[1][:14], 100 * v["cover"]) for k, v in row["test_blocks"].items()))
        print(line, flush=True)
        out["bands"]["%.2f" % tg] = row
        bands["%.2f" % tg] = bd
    return out, preds, bands, (res["rk"], robot, bw)


def plot_cross(blks, cross_preds, cross_bands, path, cross=True):
    """판마다 실기 요와 예측 범위(97%·99% 목표). cross = 그 판의 날짜가 아닌 다른 날 기록으로 만든 범위(교차 검증)인가."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    BLUE, ORANGE = "#257de0", "#f47230"                     # sim3d_replay_plot.py 와 같은 색 (모형 = 파랑, 실기 = 주황)
    INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
    plt.rcParams.update({"font.family": ["Apple SD Gothic Neo", "AppleGothic", "sans-serif"], "axes.unicode_minus": False, "font.size": 11})
    rows = []                                               # (판 번호, 시작, 끝) — 긴 판은 둘로 나눠 그림
    for b, blk in enumerate(blks):
        T = blk["t"][-1]
        rows += [(b, 0.0, T / 2), (b, T / 2, T)] if T > 4 else [(b, 0.0, T)]
    fig, axes = plt.subplots(len(rows), 1, figsize=(12.5, 2.25 * len(rows) + 0.6), dpi=130, gridspec_kw=dict(hspace=0.42), squeeze=False)
    axes = axes[:, 0]
    for ax, (b, a, e) in zip(axes, rows):
        blk, pred, bd = blks[b], cross_preds[b], cross_bands[b]
        t, y, u = blk["t"], blk["yaw"], blk["use"]
        m = (t >= a - 0.01) & (t <= e + 0.01)
        lo99, hi99 = band_of(pred, t, bd["0.99"]["q"], bd["0.99"]["delta"], bd["0.99"]["c"])
        lo97, hi97 = band_of(pred, t, bd["0.97"]["q"], bd["0.97"]["delta"], bd["0.97"]["c"])
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.spines["bottom"].set_color(AXIS)
        ax.tick_params(colors=INK2, length=0, labelsize=10)
        ax.grid(axis="y", color=GRID, lw=1)
        ax.set_axisbelow(True)
        for s0, s1 in ((0, P.SKIP), (t[u][-1], t[-1])):     # 비교에서 뺀 구간
            if s1 > a and s0 < e:
                ax.axvspan(max(s0, a), min(s1, e), color="#f3f3f3", lw=0, zorder=0)
        ax.fill_between(t[m], lo99[m], hi99[m], color=BLUE, alpha=0.16, lw=0, label="예측 범위 (목표 99%)")
        ax.fill_between(t[m], lo97[m], hi97[m], color=BLUE, alpha=0.30, lw=0, label="예측 범위 (목표 97%)")
        ax.plot(t[m], y[m], color=ORANGE, lw=1.8, solid_capstyle="round", solid_joinstyle="round", label="실기 자이로")
        ax.axhline(0, color=AXIS, lw=1, zorder=1)
        ax.set_xlim(a, e)
        ax.set_ylim(-560, 560)
        ax.set_yticks([-400, -200, 0, 200, 400])
        c97 = np.mean((y[u] >= lo97[u] - TOL) & (y[u] <= hi97[u] + TOL)) * 100
        c99 = np.mean((y[u] >= lo99[u] - TOL) & (y[u] <= hi99[u] + TOL)) * 100
        part = "" if blk["t"][-1] <= 4 else (" (앞 절반)" if a == 0 else " (뒤 절반)")
        note = "   (%s 기록으로 값과 범위를 정함)" % ("11-14" if blk["day"] == "10-31" else "10-31") if cross else ""
        ax.set_title("%s%s — 범위 안: 목표 97%% 범위 %.1f%% · 목표 99%% 범위 %.1f%%%s" % (blk["name"], part, c97, c99, note), loc="left", fontsize=10.5, color=INK, pad=4)
    axes[0].legend(loc="lower right", ncol=3, frameon=False, fontsize=9.5, labelcolor=INK2, bbox_to_anchor=(1.0, 1.13), borderaxespad=0)
    axes[-1].set_xlabel("시간 (초) · 회색 = 비교에서 뺀 처음 0.5초와 끝 0.4초 · 세로축 = 요 (°/s, + 왼쪽)", color=INK2, fontsize=10)
    axes[0].text(0, 1.36, "다른 날짜 기록으로 정한 예측 범위와 실기 (SPIKE 2배 로봇)" if cross else "저장된 맞춤으로 본 예측 범위와 실기 (SPIKE 2배 로봇)",
                 transform=axes[0].transAxes, fontsize=13, color=INK, ha="left", va="bottom")
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    print("그림 저장:", path)


# ---------------------------------------------------------------------------------------------------- 모터 각도 비교
WIN = 0.04                     # 각도 차이로 속도를 낼 때의 간격 (초). 각도 한 칸 1° → 속도 한 칸 25 °/s
MOT_TOL = 25.0


def rate(t, a, win=WIN):
    """각도 a [..., 기록] → 속도: 그 기록을 가운데 둔 win 초 사이의 각도 차이 ÷ 시간. 양 끝은 nan."""
    j0 = np.searchsorted(t, t - win / 2 - 1e-9)
    j1 = np.searchsorted(t, t + win / 2 + 1e-9, "right") - 1
    dt = t[j1] - t[j0]
    ok = (dt >= win * 0.6) & (t - t[0] >= win / 2 - 1e-9) & (t[-1] - t >= win / 2 - 1e-9)
    out = (a[..., j1] - a[..., j0]) / np.where(ok, dt, 1.0)
    out[..., ~ok] = np.nan
    return out


def motor_report(spec, worlds, blk, yaw_p, mot_p, vx_p, log=print):
    """모터 각도가 있는 판: 실기 모터 속도 ↔ 모형. yaw_p [월드, 기록], mot_p [월드, 기록, 2] (°), vx_p [월드, 기록] (m/s)."""
    t, u = blk["t"], blk["use"]
    g = spec["geometry"]["gear"]
    r = float(np.mean([w["wheel_radius"] for w in worlds]))
    b = float(np.mean([w["half_track"] for w in worlds]))
    k_v = np.radians(1.0) * g * r                       # 모터 °/s → 바퀴 둘레 속도 m/s
    k_w = g * r / (2 * b)                               # 좌우 모터 속도 차(°/s) → 바퀴가 안 미끄러질 때의 회전(°/s)
    wr = rate(t, blk["mot"].T)                          # 실기 [2, 기록]
    wp = np.stack([rate(t, mot_p[:, :, j]) for j in (0, 1)])     # 모형 [2, 월드, 기록]
    ok = u & np.isfinite(wr[0])
    med, p5, p95 = np.median(wp, 1), np.percentile(wp, 5, 1), np.percentile(wp, 95, 1)
    out = dict(records=int(ok.sum()), wheel_radius=r, half_track=b)
    log("    모터 속도 (각도를 %.0f ms 간격으로 뺀 것, 모터축 °/s). 비교한 기록 %d개" % (WIN * 1000, ok.sum()))
    for j, nm in ((0, "왼쪽"), (1, "오른쪽")):
        e = wr[j][ok] - med[j][ok]
        cov = np.mean((wr[j][ok] >= p5[j][ok] - MOT_TOL) & (wr[j][ok] <= p95[j][ok] + MOT_TOL))
        out["rms_" + "LR"[j]] = float(np.sqrt(np.mean(e ** 2)))
        out["cover_" + "LR"[j]] = float(cov)
        log("      %s: 실기 크기(RMS) %.0f · 모형 중앙값과의 차이 RMS %.0f (치우침 %+.0f) · 월드 5~95%% 범위 안 %.1f%% (폭 %.0f)" % (
            nm, np.sqrt(np.mean(wr[j][ok] ** 2)), out["rms_" + "LR"[j]], e.mean(), 100 * cov, np.median((p95[j] - p5[j])[ok])))
    fr, fp = (wr[0] + wr[1]) / 2 * k_v, np.median((wp[0] + wp[1]) / 2, 0) * k_v          # 두 바퀴 평균 = 앞으로 가는 속도 (m/s)
    tr_, tp = (wr[1] - wr[0]) * k_w, np.median((wp[1] - wp[0]), 0) * k_w                # 바퀴로 계산한 회전 (°/s)
    yp = np.median(yaw_p, 0)
    log("      두 바퀴 평균 속도: 실기 평균 %.2f m/s · 모형 %.2f m/s · 차이 RMS %.2f | 바퀴로 계산한 회전과의 차이 RMS: 실기−모형 %.0f °/s" % (
        fr[ok].mean(), fp[ok].mean(), np.sqrt(np.mean((fr - fp)[ok] ** 2)), np.sqrt(np.mean((tr_ - tp)[ok] ** 2))))
    big = ok & (np.abs(tr_) > 150) & (np.abs(tp) > 150)
    if big.sum() > 20:                                    # 자이로 회전 ÷ 바퀴로 계산한 회전: 1 보다 작을수록 바퀴가 헛돈다
        out["slip_real"], out["slip_model"] = float(np.median(blk["yaw"][big] / tr_[big])), float(np.median(yp[big] / tp[big]))
        log("      자이로 회전 ÷ 바퀴로 계산한 회전 (도는 구간 %d개 기록의 중앙값): 실기 %.2f · 모형 %.2f  (윤거 %.0f mm · 바퀴 지름 %.1f mm 로 계산)" % (
            big.sum(), out["slip_real"], out["slip_model"], 2000 * b, 2000 * r))
    # 강제 회전(라인을 놓쳐 도는 구간)마다: 들어갈 때의 속도, 끝의 회전과 바퀴 속도
    bank = np.array([bool(x["bank"]) for x in blk["rec"]])
    rows, i, n = [], 0, len(t)
    while i < n:
        if bank[i] and (i == 0 or not bank[i - 1]):
            j = i
            while j + 1 < n and bank[j + 1]:
                j += 1
            if t[j] - t[i] >= 0.12 and u[i] and u[j]:
                pre = (t >= t[i] - 0.06) & (t <= t[i]) & np.isfinite(fr)
                end = (t >= t[j] - 0.06) & (t <= t[j]) & np.isfinite(fr)
                if pre.sum() >= 3 and end.sum() >= 3:
                    rows.append(dict(t0=float(t[i]), t1=float(t[j]), dir=blk["rec"][i]["bdir"], steer=float(np.mean(blk["steer"][end])),
                                     v_in=(float(fr[pre].mean()), float(fp[pre].mean()), float(np.median(vx_p, 0)[pre].mean())),
                                     yaw=(float(blk["yaw"][end].mean()), float(yp[end].mean())),
                                     wl=(float(wr[0][end].mean()), float(med[0][end].mean())), wr=(float(wr[1][end].mean()), float(med[1][end].mean())),
                                     kin=(float(tr_[end].mean()), float(tp[end].mean()))))
            i = j + 1
        else:
            i += 1
    out["pivots"] = rows
    if rows:
        log("      강제 회전 %d번 (0.12초 넘는 것). 들어갈 때 = 시작 전 60 ms, 끝 = 마지막 60 ms. 값은 실기 / 모형 중앙값" % len(rows))
        log("        구간(초)      방향  끝 조향 | 들어갈 때 바퀴 속도 m/s (모형의 실제 앞 속도) | 끝 회전 °/s (자이로) | 끝 모터 속도 °/s 왼쪽 · 오른쪽 | 끝 회전 ÷ 바퀴로 계산한 회전")
        for x in rows:
            log("        %5.2f~%5.2f   %s    %+4.0f   | %5.2f / %5.2f (%5.2f)                        | %+5.0f / %+5.0f       | %+5.0f / %+5.0f · %+5.0f / %+5.0f | %.2f / %.2f" % (
                x["t0"], x["t1"], "왼" if x["dir"] == "L" else "오", x["steer"], x["v_in"][0], x["v_in"][1], x["v_in"][2], x["yaw"][0], x["yaw"][1],
                x["wl"][0], x["wl"][1], x["wr"][0], x["wr"][1],
                x["yaw"][0] / x["kin"][0] if abs(x["kin"][0]) > 30 else float("nan"), x["yaw"][1] / x["kin"][1] if abs(x["kin"][1]) > 30 else float("nan")))
    return out


def report(spec, fit, items, nthread, plot=""):
    """저장된 맞춤(로봇 값 200개 + 범위 설정)으로 판들을 재생해 포함률을 낸다."""
    fin = fit["final"]
    worlds = make_worlds(spec, fin["robot_keys"], np.array(fin["robot"]))
    blks = load_blocks(items)
    preds, extra = {}, {}
    for b, blk in enumerate(blks):
        if "mot" in blk:                                   # 모터 각도가 있는 기록 → 모형의 모터 각도도 함께
            preds[b], mot, vx = sim_block_motor(spec, worlds, blk, nthread)
            extra[b] = (mot, vx)
        else:
            preds[b] = sim_block(spec, worlds, blk, nthread)
    print("저장된 맞춤(%s, 맞춘 판 %d개)으로 재생 — 월드 %d개" % (fit["made"], len(fit["blocks"]), len(worlds)))
    for b, blk in enumerate(blks):
        r = raw_cover(preds, blks, [b])
        line = "  %-34s 기록 %4d개 · 중앙값 예측의 차이 RMS %4.1f · 월드 그대로 90%% 범위 %5.1f%% / 최소~최대 %5.1f%%" % (blk["name"], r["records"], r["rms_median"], 100 * r["cover_90"], 100 * r["cover_full"])
        for tg, bd in fin["bands"].items():
            s = band_cover(preds, blks, [b], bd)
            line += " · 목표 %.0f%% 범위 %5.1f%% (폭 %.0f)" % (float(tg) * 100, 100 * s["cover"], s["width"])
        print(line)
        if blk.get("brake"):
            print("    브레이크 기록 %d개 (양쪽 바퀴 −100 으로 재생)" % blk["brake"])
        if len(blk.get("gyro0", [])) >= 3:
            gb = [w["gyro_bias"] for w in worlds if "gyro_bias" in w]
            print("    출발 전 가만히 있을 때의 자이로: 평균 %+.2f °/s (최소 %+.2f · 최대 %+.2f)%s" % (
                blk["gyro0"][0] / 100, blk["gyro0"][1] / 100, blk["gyro0"][2] / 100,
                " — 모형이 쓰는 좌우 치우침 %+.0f~%+.0f °/s" % (min(gb), max(gb)) if gb else ""))
        if len(blk.get("bat", [])) >= 4 and blk["bat"][2]:
            bv = [w["battery_v"] for w in worlds]
            print("    배터리: 출발 전 %.2f V · 달리는 중 평균 %.2f V · 최저 %.2f V · 멈춘 직후 %.2f V — 모형이 쓰는 전압 %.1f~%.1f V" % (
                blk["bat"][0] / 1000, blk["bat"][2] / 1000, blk["bat"][3] / 1000, blk["bat"][1] / 1000, min(bv), max(bv)))
        if b in extra:
            motor_report(spec, worlds, blk, preds[b], extra[b][0], extra[b][1])
    allb = list(range(len(blks)))
    print("  합계: " + " · ".join("목표 %.0f%% 범위 %.1f%%" % (float(tg) * 100, 100 * band_cover(preds, blks, allb, bd)["cover"]) for tg, bd in fin["bands"].items()))
    if plot:
        plot_cross(blks, preds, {b: fin["bands"] for b in allb}, plot, cross=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", action="store_true", help="저장된 맞춤으로 재생만")
    ap.add_argument("--log", action="append", default=[], help="--report 에서 볼 기록: 파일이름:판번호 (diag_logs 안). 여러 번 쓸 수 있음")
    ap.add_argument("--plot", default="", help="그림 저장 경로")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--quick", action="store_true", help="도구가 도는지만 빠르게 점검 (찾기를 아주 짧게 — 이 결과는 쓰지 말 것, --out 을 다른 곳으로)")
    args = ap.parse_args()
    try:
        import mujoco  # noqa: F401
        from mujoco import rollout
    except ImportError as e:
        sys.exit("MuJoCo 가 없는 파이썬입니다 (%s). ~/.venvs/lfsim3d/bin/python 으로 실행하세요." % e)
    nthread = os.cpu_count()
    spec = R.load_spec()
    spec["motor"]["J_follows_kkr"] = bool(spec["fit"].get("J_follows_kkr"))
    if args.report:
        items = [(a.rsplit(":", 1)[0], int(a.rsplit(":", 1)[1]), "새 기록") for a in args.log] or BLOCKS
        report(spec, json.load(open(args.out, encoding="utf-8")), items, nthread, args.plot)
        rollout.shutdown_persistent_pool()
        return
    blks = load_blocks()
    budget = (150, 100, 1) if args.quick else (1000, 700, 8)
    days = sorted({b["day"] for b in blks})
    result = dict(_note="sim3d_fit.py 가 만든 파일. 실기 블랙박스로 좁힌 값(로봇 값 200개)과 보정한 예측 범위. 사양 파일(spike_2x.json)에는 맞춘 값이 없다.",
                  made=time.strftime("%Y-%m-%d"), spec="spike_2x.json",
                  method=dict(eps=EPS, worlds=N_WORLDS, tol=TOL, skip=P.SKIP, skip_end=P.SKIP_END, band_q=BAND_Q, band_delta_ms=BAND_DELTA, seed=args.seed),
                  blocks=[dict(name=b["name"], day=b["day"], records=int(b["use"].sum()), seconds=float(b["t"][-1])) for b in blks], cross=[])
    cross_preds, cross_bands = {}, {}
    t0 = time.time()
    for i, day in enumerate(days):                          # 한 날짜로 맞추고 다른 날짜로 확인
        cal = [b for b in range(len(blks)) if blks[b]["day"] == day]
        test = [b for b in range(len(blks)) if blks[b]["day"] != day]
        out, preds, bands, _ = run_split(spec, blks, cal, test, nthread, args.seed + i, "%s 기록으로 맞춤 → 다른 날 기록으로 확인" % day, budget)
        out["fit_day"] = day
        result["cross"].append(out)
        for b in test:
            cross_preds[b], cross_bands[b] = preds[b], bands
    out, preds, bands, (rk, robot, bw) = run_split(spec, blks, list(range(len(blks))), [], nthread, args.seed + len(days), "다섯 판 모두로 맞춤 (다음 블랙박스를 예측할 때 쓸 것)", budget)
    out.update(robot_keys=rk, robot=[[float("%.6g" % v) for v in row] for row in robot], bands=bands, best=bw,
               blocks_cover={b["name"]: {tg: band_cover(preds, blks, [i], bd) for tg, bd in bands.items()} for i, b in enumerate(blks)})
    result["final"] = out
    rollout.shutdown_persistent_pool()
    # 교차 검증 요약: 두 방향을 합쳐서 (기록 수로 가중)
    print("\n== 요약: 다른 날짜 기록에서의 포함률 (두 방향 합)")
    n = sum(c["raw_test"]["records"] for c in result["cross"])
    summ = dict(records=int(n), raw_cover_90=sum(c["raw_test"]["cover_90"] * c["raw_test"]["records"] for c in result["cross"]) / n,
                raw_cover_full=sum(c["raw_test"]["cover_full"] * c["raw_test"]["records"] for c in result["cross"]) / n, bands={})
    print("   월드들 그대로(예전 정의): 가운데 90%% 범위 %.1f%% · 최소~최대 %.1f%%" % (100 * summ["raw_cover_90"], 100 * summ["raw_cover_full"]))
    for tg in TARGETS:
        k = "%.2f" % tg
        cov = sum(c["bands"][k]["test"]["cover"] * c["bands"][k]["test"]["records"] for c in result["cross"]) / n
        wid = sum(c["bands"][k]["test"]["width"] * c["bands"][k]["test"]["records"] for c in result["cross"]) / n
        summ["bands"][k] = dict(cover=cov, width=wid, each=[c["bands"][k]["test"]["cover"] for c in result["cross"]])
        print("   목표 %.0f%% 범위: %.1f%% (방향별 %s) · 평균 폭 %.0f °/s" % (tg * 100, 100 * cov, " / ".join("%.1f%%" % (100 * x) for x in summ["bands"][k]["each"]), wid))
    result["cross_summary"] = summ
    result["seconds"] = time.time() - t0
    json.dump(result, open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("저장: %s (%.0f초)" % (args.out, result["seconds"]))
    if args.plot:
        plot_cross(blks, cross_preds, cross_bands, args.plot)


if __name__ == "__main__":
    main()
