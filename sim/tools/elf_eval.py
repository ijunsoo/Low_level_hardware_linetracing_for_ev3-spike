# Robotex 'Line Following Enhanced' 연습 경기장(트랙 elf)에서 EV3 프로그램 평가 — 규정대로 기록을 셈
#   본 기록 = 출발 문 → 속도 제한 문 (센서가 지나는 순간). 속도 제한 구역(속도 제한 문 → 결승선 400mm)을
#   평균 0.5m/s보다 빨리 지나면 구역에서 쓴 시간을 더함. 갈림길은 지름길이 판정선이지만, 그려진 다른 선(먼 길)
#   40mm 안에 있으면 이탈로 보지 않음 (먼 길로 돌아 판정선과 다시 만나면 그 자리부터 진행)
#   시작 버튼 기다림(while Button.CENTER ...)은 저절로 뺌
#   python3 sim/tools/elf_eval.py elf/elf_base.py                      (기본 월드 + 무작위 8월드)
#   python3 sim/tools/elf_eval.py elf/elf_base.py elf/elf_fast.py --worlds 16 --sub "pid_control(85, 50=>pid_control(85, 60"
import argparse
import contextlib
import io
import json
import os
import re
import sys
from multiprocessing import Pool

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import numpy as np      # noqa: E402
import core             # noqa: E402
import eval_lf3 as EV   # noqa: E402

ZONE_V = 500.0          # 속도 제한 (mm/s)
BUTTON_WAIT = re.compile(r"^\s*while Button\.CENTER (not )?in \w+\.buttons\.pressed\(\):\n\s+wait\(\d+\)[^\n]*\n", re.M)


def load(path, subs):
    src = open(path, encoding="utf-8").read()
    src = BUTTON_WAIT.sub("", src)
    for a, b in subs:
        assert a in src, "바꿀 글자를 못 찾음: %r" % a
        src = src.replace(a, b)
    return src


def world(params, k):
    # 웹과 같은 무작위: 구동 지연은 로봇 값 ±8ms, 회전 미끄러짐은 로봇 값 ±7%
    w = float(params.get("w_eff_scale", 1.0))
    lag = float(params.get("cmd_lag_ms") or 0.0)
    a = dict(noise=[0.3, 2.0], lag=[3, 8], cmdlag=[max(0.0, lag - 8), lag + 8], imulag=[0, 20],
             weff=[w * 1.4 / 1.5, w * 1.6 / 1.5], wob=[0.005, 0.035])
    p, off = EV.world(params, k, a)
    dead = float(params.get("turn_deadband_dc") or 0.0)
    if dead > 0:
        # 스키드 회전 문턱은 바닥·배터리·바퀴 고무에 따라 다르다 → 로봇 값 ±30%
        p = dict(p, turn_deadband_dc=dead * float(np.random.default_rng(97000 + k).uniform(0.7, 1.3)))
    sig = float(params.get("sensor_sigma_mm") or 0.0)
    if sig > 0:
        # 센서 발자국(가우스 σ, 실기 스캔 3.75~4mm)은 센서 높이·각도에 따라 → 로봇 값 ±15%
        p = dict(p, sensor_sigma_mm=sig * float(np.random.default_rng(98000 + k).uniform(0.85, 1.15)))
    return p, off


def run(args):
    name, src, prof, over, k, limit = args
    params = dict(core.load_profile(prof), **over)
    off = 0.0
    if k >= 0:
        params, off = world(params, k)
    track = core.make_track("elf", params["line_width_mm"])
    sim = core.Sim(params, track, start_lateral_mm=off, time_limit_s=limit, seed=max(k, 0))
    sim.LOST_MM = 200.0
    core.SIM = sim
    g = track.gates
    hit = {}
    orig = sim.advance

    def advance(dt):
        orig(dt)
        s = sim.max_progress_mm
        for key, v in g.items():
            if key not in hit and s >= v:
                hit[key] = sim.t
    sim.advance = advance
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        try:
            exec(compile(src, name, "exec"), {"__name__": "__main__"})
        except (core.SimDone, SystemExit):
            pass
    r = sim.result or {"reason": "end", "time_s": sim.t, "progress_mm": sim.max_progress_mm}
    lap = hit["speed_zone"] - hit["start"] if "speed_zone" in hit and "start" in hit else None
    zone_v = pen = None
    if r["reason"] == "finish" and "speed_zone" in hit:
        dt = sim.t - hit["speed_zone"]
        zone_v = (track.length - g["speed_zone"]) / max(dt, 1e-9)
        pen = dt if zone_v > ZONE_V else 0.0
    return dict(name=name, k=k, reason=r["reason"], t=r["time_s"], progress=r.get("progress_mm", 0.0),
                lap=lap, zone_v=zone_v, pen=pen, lat=r.get("mean_lat_mm"), out=out.getvalue()[-300:])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("programs", nargs="+")
    ap.add_argument("--profile", default="ev3_elf")
    ap.add_argument("--prof", default="", help="프로파일 덮어쓰기 JSON")
    ap.add_argument("--worlds", type=int, default=8, help="무작위 월드 수 (기본 월드는 늘 포함)")
    ap.add_argument("--sub", action="append", default=[], help='"OLD=>NEW" (모든 프로그램에)')
    ap.add_argument("--limit", type=float, default=90.0)
    ap.add_argument("--verbose", action="store_true", help="판마다 결과")
    args = ap.parse_args()
    subs = [tuple(s.split("=>", 1)) for s in args.sub]
    over = json.loads(args.prof) if args.prof else {}
    jobs = [(p, load(p, subs), args.profile, over, k, args.limit) for p in args.programs for k in range(-1, args.worlds)]
    with Pool() as pool:
        res = pool.map(run, jobs, chunksize=1)
    track = core.make_track("elf")
    print("트랙 elf: 판정선 %.0fmm · 본 기록 = 출발 문(%.0f) → 속도 제한 문(%.0f) · 구역 %.0fmm는 %.1fm/s 이하" % (
        track.length, track.gates["start"], track.gates["speed_zone"], track.length - track.gates["speed_zone"], ZONE_V / 1000))
    for p in args.programs:
        R = [r for r in res if r["name"] == p]
        fin = [r for r in R if r["reason"] == "finish"]
        tot = [r["lap"] + r["pen"] for r in fin]
        print("\n%s\n  완주 %d/%d · 기록(본 기록 + 벌칙) 평균 %s · 가장 빠름 %s · 구역 평균 속도 %s" % (
            p, len(fin), len(R), ("%.2f초" % np.mean(tot)) if tot else "-", ("%.2f초" % min(tot)) if tot else "-",
            ("%.2fm/s" % (np.mean([r["zone_v"] for r in fin]) / 1000)) if fin else "-"))
        base = [r for r in R if r["k"] == -1][0]
        print("  기본 월드: %s %.1f초 진행 %.0fmm%s" % (base["reason"], base["t"], base["progress"],
              (" · 본 기록 %.2f초 · 벌칙 %.2f초" % (base["lap"], base["pen"] or 0)) if base["lap"] is not None and base["pen"] is not None else ""))
        if args.verbose or len(fin) < len(R):
            for r in R:
                if args.verbose or r["reason"] != "finish":
                    print("    월드 %2d: %-7s %5.1f초 진행 %5.0fmm%s" % (r["k"], r["reason"], r["t"], r["progress"],
                          (" 본 기록 %.2f초 구역 %.2fm/s" % (r["lap"], r["zone_v"] / 1000)) if r["zone_v"] else ""))


if __name__ == "__main__":
    main()
