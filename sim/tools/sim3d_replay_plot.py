#!/usr/bin/env python3
"""sim3d_replay.py 가 저장한 시계열(--npz)로 그림을 그린다: 실기 자이로와 3D 모형의 예측 범위.

  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_replay.py --npz /tmp/r.npz --json /tmp/r.json
  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_replay_plot.py /tmp/r.npz /tmp/r.json docs/img/sim3d_phase0_replay.png

위 칸 = 요(회전 속도), 아래 얇은 칸 = 그때의 조향 명령. 두 값은 단위가 달라 축을 따로 쓴다.
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

# 색: 범주 1번 파랑 = 모형, 2번 주황 = 실기 (색각 이상에서도 구별되는 조합으로 검증한 값). 글자는 글자색만 쓴다.
BLUE, ORANGE = "#257de0", "#f47230"
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
plt.rcParams.update({"font.family": ["Apple SD Gothic Neo", "AppleGothic", "sans-serif"], "axes.unicode_minus": False, "font.size": 11})


def style(ax):
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(AXIS)
    ax.tick_params(colors=INK2, length=0, labelsize=10)
    ax.grid(axis="y", color=GRID, lw=1)
    ax.set_axisbelow(True)


def main():
    npz, js, out = sys.argv[1:4]
    z = np.load(npz, allow_pickle=True)
    res = json.load(open(js, encoding="utf-8"))
    sname = "10-31 넓은 로봇"
    k = sname + "|0"
    t, real, pred, steer, use = z[k + "|t"], z[k + "|real"], z[k + "|pred"][1:], z[k + "|steer"], z[k + "|use"]
    lo, mid, hi = np.percentile(pred, 5, 0), np.median(pred, 0), np.percentile(pred, 95, 0)
    half = t[-1] / 2
    fig, axes = plt.subplots(4, 1, figsize=(12.5, 8.2), dpi=130, gridspec_kw=dict(height_ratios=[3.2, 1, 3.2, 1], hspace=0.16))
    for row, (a, b) in enumerate(((0, half), (half, t[-1]))):
        ax, ax2 = axes[2 * row], axes[2 * row + 1]
        m = (t >= a - 0.01) & (t <= b + 0.01)
        for x in (ax, ax2):
            style(x)
            x.set_xlim(a, b)
            for s0, s1 in ((0, 0.5), (t[use][-1], t[-1])):                 # 비교에서 뺀 구간
                if s1 > a and s0 < b:
                    x.axvspan(max(s0, a), min(s1, b), color="#f3f3f3", lw=0, zorder=0)
        ax.fill_between(t[m], lo[m], hi[m], color=BLUE, alpha=0.22, lw=0, label="3D 모형: 월드 %d개 가운데 90%%가 든 범위" % res["worlds"])
        ax.plot(t[m], mid[m], color=BLUE, lw=2, solid_capstyle="round", solid_joinstyle="round", label="3D 모형: 월드들의 중앙값")
        ax.plot(t[m], real[m], color=ORANGE, lw=2, solid_capstyle="round", solid_joinstyle="round", label="실기 자이로")
        ax.axhline(0, color=AXIS, lw=1, zorder=1)
        ax.set_ylim(-520, 520)
        ax.set_yticks([-400, -200, 0, 200, 400])
        ax.set_ylabel("요 (°/s, + 왼쪽)", color=INK2, fontsize=10)
        ax.tick_params(labelbottom=False)
        ax2.plot(t[m], -steer[m], color=INK2, lw=1.5, solid_joinstyle="round")
        ax2.axhline(0, color=AXIS, lw=1, zorder=1)
        ax2.set_ylim(-115, 115)
        ax2.set_yticks([-100, 0, 100])
        ax2.set_ylabel("조향 명령\n(+ 왼쪽)", color=INK2, fontsize=10)
        if row == 1:
            ax2.set_xlabel("기록 시작부터의 시간 (초)", color=INK2, fontsize=10)
        for s0, s1 in ((0, 0.5), (t[use][-1], t[-1])):
            if s1 > a and s0 < b:
                ax.text((max(s0, a) + min(s1, b)) / 2, -470, "비교에서 뺀 구간", color=INK2, fontsize=9, ha="center", va="bottom")
    r = res["sets"][sname]
    fig.suptitle("실기 자이로와 3D 모형의 예측 — 넓은 2배 로봇, 2026-10-31 기록 6.2초", x=0.065, y=0.975, ha="left", color=INK, fontsize=15, fontweight="bold")
    fig.text(0.065, 0.928, "모형의 숫자는 조립도·부품 무게·모터 공개값과 가정한 범위에서만 나왔다(실기 기록으로 맞추지 않음). 같은 날 세 판에서 실기 값의 %.0f%%가 이 범위 안, 중앙값과의 차이(RMS) %.0f °/s."
             % (r["cover_90"] * 100, r["rms_median"]), color=INK2, fontsize=10.5, ha="left")
    h, lab = axes[0].get_legend_handles_labels()
    order = [2, 1, 0]
    fig.legend([h[i] for i in order], [lab[i] for i in order], loc="upper left", bbox_to_anchor=(0.058, 0.915), ncol=3, frameon=False, fontsize=10.5, labelcolor=INK, handlelength=1.8, columnspacing=2.2)
    fig.subplots_adjust(left=0.075, right=0.985, top=0.855, bottom=0.07)
    fig.savefig(out, facecolor="white")
    print("그림 저장:", out)


if __name__ == "__main__":
    main()
