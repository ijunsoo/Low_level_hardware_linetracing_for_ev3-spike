#!/usr/bin/env python3
"""정밀 모드(3D) 0단계: 실기 블랙박스 재생 비교.

실기 기록에 남은 조향 명령을, 사양만으로 만든 3D 로봇(sim/sim3d/robot.py)에 그대로 넣고
모형의 회전 속도(요)를 실기 자이로와 비교한다. 사양으로 알 수 없는 값은 범위에서 뽑은 여러 '월드'로 돌려서
실기 값이 예측 범위 안에 드는지 본다. 실기 기록에 맞춘 값은 없다.

  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_replay.py                    월드 200개, 결과 표
  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_replay.py --worlds 64        빠르게
  ~/.venvs/lfsim3d/bin/python sim/tools/sim3d_replay.py --json 경로 --npz 경로   숫자·시계열 저장 (그림은 sim3d_replay_plot.py)

재생 방법
  · 기록 간격은 4 ms, 프로그램은 약 1.4 ms 마다 명령을 바꾼다 → 기록 사이의 명령은 직선으로 이어 붙인다.
  · 기록의 요 값은 그 줄의 명령을 내기 직전에 읽은 값이다 → 모형의 요를 (기록 시각 − 자이로 늦음)에서 읽는다.
  · 기록 시작 순간 로봇의 속도는 모른다 → 직진 0.4초 뒤, 기록의 처음 0.4초를 거꾸로 이어 붙여 달리던 상태를 만들고
    기록의 처음 0.5초는 비교에서 뺀다. (0.3초로는 모자랐다: 11-14 v4 둘째 판은 처음 0.4초 동안 조향 95인데도
    요가 0에서 천천히 올라가, 기록 직전에 로봇이 막혀 있었던 것으로 보인다.)
  · 기록의 끝 0.4초도 뺀다. 기록은 달리기를 멈춘 순간에 끝나므로 손으로 잡거나 부딪힌 구간일 수 있다.
    (6판 가운데 4판이 끝 0.2~0.5초에 조향과 반대로 돈다: 10-31 6초·const, 11-14 v4 첫 판·v6.)
  · 12바이트 기록(dist/spike_final_2x_v6m_abc.py)에는 좌우 모터 각도가 있다 → load() 가 blk["mot"] 로 주고,
    replay_motor() 가 모형의 모터 각도를 같은 시각에서 읽어 준다 (비교 표는 sim3d_fit.py --report).
  · 브레이크 기록(파워 0)은 양쪽 바퀴 −100 으로 재생한다 (완성판의 BRK_OUT = −100 일 때).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "sim"))
sys.path.insert(0, HERE)
import bb_parse as B           # noqa: E402
from sim3d import robot as R   # noqa: E402

LOGS = os.path.join(ROOT, "diag_logs")
# 묶음마다: 로봇 사양 파일, (파일, 몇 번째 판, 정지 몇 ms 전부터) — 2배 로봇의 8바이트 기록 가운데 제대로 달린 판
SETS = {
    "10-31 넓은 로봇": dict(spec="spike_2x.json", items=[("bb_2026-10-31_2x_6s.txt", 0, None), ("bb_2026-10-31_2x_const.txt", 0, None), ("bb_2026-10-31_2x_final.txt", 0, -1100)]),
    "11-14 v4·v6": dict(spec="spike_2x.json", items=[("bb_2026-11-14_2x_v4abc_runs.txt", 0, None), ("bb_2026-11-14_2x_v4abc_runs.txt", 1, None), ("bb_2026-11-14_v6_spike_and_ev3_runs.txt", 0, None)]),
    # 모형을 고치는 동안 보지 않은 기록. 실물의 폭은 모른다 → 136 mm 도면대로라고 가정한 사양으로 재생
    "11-14 좁힌 로봇(136 mm 도면 가정)": dict(spec="spike_2x_track136.json", ref2d=False, items=[("bb_2026-11-14_2x_v3abc_valuefix_runs.txt", 1, None), ("bb_2026-11-14_2x_v3abc_valuefix_runs.txt", 2, None)]),
}
DT = 0.0005
T_REST, T_STRAIGHT, T_MIRROR = 0.2, 0.4, 0.4       # 가만히 · 직진 · 기록 처음을 거꾸로
LEAD = T_REST + T_STRAIGHT + T_MIRROR
SKIP = 0.5                                          # 기록 처음 0.5초는 비교에서 뺌 (시작 상태를 모름)
SKIP_END = 0.4                                      # 기록 끝 0.4초도 뺌 (멈추려고 손으로 잡거나 부딪힌 구간일 수 있음)
HEX = set("0123456789abcdef")


# ---------------------------------------------------------------------------------------------------- 기록 읽기
def blocks(path):
    """파일 안의 모든 판(BB 머리줄마다 하나)."""
    out, hdr, data, inside, extra = [], None, "", False, {}

    def flush():
        if hdr is None:
            return
        raw = bytes.fromhex(data[:len(data) // 2 * 2])
        w = hdr["w"]
        rows = [raw[i:i + w] for i in range(0, len(raw) - w + 1, w)]
        out.append((hdr, rows[::-1] if hdr["newest_first"] else rows))

    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.strip()
        if line.startswith(("GYRO0,", "BAT,")):                         # v6m: 그 판의 BB 줄보다 먼저 찍힌다
            try:
                extra[line.split(",")[0].lower()] = [int(x) for x in line.split(",")[1:]]
            except ValueError:
                pass
            inside = False
        elif line.startswith("BB,"):
            flush()
            p = line.split(",")
            hdr = dict(ms=int(p[1]), n=int(p[2]), w=int(p[3]), value=[int(x) for x in p[4:10]],
                       newest_first=len(p) > 10 and p[10] == "new", edge=len(p) > 11 and p[11] == "edge", ml=len(p) > 12 and p[12] == "ml", **extra)
            data, inside, extra = "", True, {}
        elif line.startswith("BBD,") and hdr is not None:
            data += line[4:]
        elif inside and line and set(line.lower()) <= HEX:
            data += line.lower()
        elif line:
            inside = inside and line.startswith("BBD")
    flush()
    return out


def load(fname, k, t_from):
    """한 판 → 시각(초, 첫 기록 = 0) · 좌우 duty · 실기 요(°/s, + = 왼쪽). 끝의 들어 올린 구간은 뺀다."""
    hdr, rows = blocks(os.path.join(LOGS, fname))[k]
    d = [r for r in B.decode(hdr, rows) if t_from is None or r["t"] >= t_from]
    end = len(d)
    while end > 0 and max(d[end - 1]["rL"], d[end - 1]["rR"], d[end - 1]["rF"]) <= 2:
        end -= 1
    lifted = len(d) - end
    d = d[:end]
    # 브레이크 기록(파워 0): 완성판은 그동안 양쪽 바퀴를 −100 으로 돌린다 (BRK_OUT = −100. 다른 값이면 여기를 고칠 것)
    duty = np.array([(-1.0, -1.0) if r["power"] == 0 else R.duties(r["steer"], r["power"]) for r in d])
    t = np.array([r["t"] - d[0]["t"] for r in d]) / 1000.0
    blk = dict(name="%s #%d" % (os.path.basename(fname).replace("bb_2026-", "").replace(".txt", ""), k), rec=d, lifted=lifted,
               use=(t >= SKIP) & (t <= t[-1] - SKIP_END),
               t=t, duty=duty, brake=int(sum(r["power"] == 0 for r in d)),
               steer=np.clip(np.array([r["steer"] for r in d], float), -100, 100),
               yaw=np.array([r["yaw"] + 4.0 for r in d]))             # 기록은 8로 나눠 내림 → +4 가 가운데
    if d and "mL" in d[0]:                                             # 모터 각도 (°, 첫 기록 = 0, 전진 +)
        blk["mot"] = np.array([[r["mL"] - d[0]["mL"], r["mR"] - d[0]["mR"]] for r in d], float)
    for key in ("gyro0", "bat"):
        if hdr.get(key):
            blk[key] = hdr[key]
    return blk


# ---------------------------------------------------------------------------------------------------- 재생
def command(blk, tau):
    """기록 시작을 0으로 한 시각 tau(초)의 명령 (왼쪽, 오른쪽 duty)."""
    t, u = blk["t"], blk["duty"]
    x = np.where(tau >= 0, tau, -tau)                                  # 시작 전은 처음을 거꾸로
    out = np.stack([np.interp(x, t, u[:, 0]), np.interp(x, t, u[:, 1])], -1)
    p = max(u[0].max(), 0.2)
    out[tau < -T_MIRROR] = (p, p)                                      # 그 전은 직진
    out[tau < -T_MIRROR - T_STRAIGHT] = 0.0                            # 맨 처음은 가만히
    return out


def simulate(models, ctrl, nthread, chunk=2000, cols=None):
    """월드마다 다른 모형·다른 명령으로 한꺼번에 돌린다. → [월드, 스텝, 4] = 요(rad/s), 앞 속도, 바퀴 속도 L·R
    (cols 를 주면 그 sensordata 칸들)"""
    cols = [R.S_YAW, R.S_VX, R.S_WL, R.S_WR] if cols is None else list(cols)
    import mujoco
    from mujoco import rollout
    full = mujoco.mjtState.mjSTATE_FULLPHYSICS
    d0 = mujoco.MjData(models[0])
    s0 = np.zeros(mujoco.mj_stateSize(models[0], full))
    mujoco.mj_getState(models[0], d0, s0, full)
    datas = [mujoco.MjData(models[0]) for _ in range(nthread)]
    nb, n = ctrl.shape[:2]
    st = np.tile(s0, (nb, 1))
    out = np.empty((nb, n, len(cols)), np.float32)
    for a in range(0, n, chunk):
        s, sens = rollout.rollout(models, datas, st, ctrl[:, a:a + chunk], control_spec=int(mujoco.mjtState.mjSTATE_CTRL), persistent_pool=True)
        st = s[:, -1]
        out[:, a:a + chunk] = sens[:, :, cols]
    return out


def replay(models, worlds, blk, nthread, cols=None):
    """한 판을 모든 월드에서 재생 → 기록 시각마다의 모형 요 [월드, 기록] (°/s), 전체 시계열, 그 시각 축."""
    n = int(math.ceil((LEAD + blk["t"][-1] + 0.01) / DT))
    tau = np.arange(n) * DT - LEAD
    ctrl = np.stack([command(blk, tau - w["cmd_delay_ms"] / 1000.0) for w in worlds])
    sim = simulate(models, ctrl, nthread, cols=cols)
    yaw = np.degrees(sim[:, :, 0])
    # 자이로가 읽는 값 = 배율 × 실제 회전 속도 + 영점 오차 (둘 다 월드의 값, 없으면 1과 0)
    pred = np.stack([w.get("gyro_scale", 1.0) * np.interp(blk["t"] - w["gyro_lag_ms"] / 1000.0, tau, yaw[i]) + w.get("gyro_bias", 0.0)
                     for i, w in enumerate(worlds)])
    return pred, sim, tau


def replay_motor(models, worlds, blk, nthread, gear):
    """replay() 에 더해 기록 시각마다의 모형 모터 각도와 앞 속도.
    → 요 [월드, 기록] (°/s) · 모터 각도 [월드, 기록, 2] (°, 첫 기록 = 0, 전진 +, 모터축 = 바퀴 각도 ÷ 기어) · 앞 속도 [월드, 기록] (m/s).
    모터 각도는 기록 시각 그대로에서 읽는다 (각도 센서가 늦다면 월드의 enc_lag_ms)."""
    pred, sim, tau = replay(models, worlds, blk, nthread, cols=[R.S_YAW, R.S_VX, R.S_ML, R.S_MR])
    ang = np.degrees(np.cumsum(sim[:, :, 2:4], axis=1, dtype=np.float64) * DT) / gear     # 회전자 속도(바퀴 각도 기준, rad/s)를 적분
    mot = np.empty((len(worlds), len(blk["t"]), 2))
    vx = np.empty((len(worlds), len(blk["t"])))
    for i, w in enumerate(worlds):
        tq = blk["t"] - w.get("enc_lag_ms", 0.0) / 1000.0
        for j in (0, 1):
            mot[i, :, j] = np.interp(tq, tau, ang[i, :, j])
        vx[i] = np.interp(blk["t"], tau, sim[i, :, 1])
    return pred, mot - mot[:, :1], vx


# ---------------------------------------------------------------------------------------------------- 비교
def hold_mask(blk, hold_ms=100, band=16):
    """조향이 hold_ms 동안 거의 일정했던 기록 (정적 관계를 볼 자리)과 그 평균 조향."""
    t, s = blk["t"] * 1000, blk["steer"]
    ok, mean = np.zeros(len(t), bool), np.zeros(len(t))
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] - hold_ms)
        if t[i] - t[j] >= hold_ms * 0.8 and s[j:i + 1].max() - s[j:i + 1].min() <= band:
            ok[i], mean[i] = True, s[j:i + 1].mean()
    return ok, mean


def onsets(blk, calm=40, big=90, hold_ms=160, pre_ms=40):
    """조향이 작다가(|조향| < calm) 갑자기 최대 근처(≥ big)로 가서 hold_ms 동안 유지된 순간들."""
    t, s = blk["t"] * 1000, blk["steer"]
    out, i = [], 1
    while i < len(t):
        if abs(s[i]) >= big and abs(s[i - 1]) < big:
            j0 = np.searchsorted(t, t[i] - pre_ms)
            j1 = np.searchsorted(t, t[i] + hold_ms)
            if j1 < len(t) and np.all(np.abs(s[j0:i]) < calm) and np.all(np.abs(s[i:j1 + 1]) >= big) and np.all(np.sign(s[i:j1 + 1]) == np.sign(s[i])):
                out.append(i)
                i = j1
        i += 1
    return out


def spearman(a, b):
    ra, rb = np.argsort(np.argsort(a)), np.argsort(np.argsort(b))
    return float(np.corrcoef(ra, rb)[0, 1])


def ref_2d(blk):
    """실기 기록에 맞춰 둔 기존 2D 모형으로 같은 판을 재생 (비교 기준)."""
    import bb_replay
    out = {}
    for name, prof, over in (("2D 맞춤(10-31)", "spike_3s_geo2x", {}),
                             ("2D 맞춤(11-14)", "spike_3s_geo2", dict(gear_ratio=2.0, motor_tau_s=0.115, motor_tau_dn_s=0.115, yaw_tau_s=0.08, yaw_tau_dn_s=0.035, w_eff_scale=1.6, cmd_lag_ms=40.0))):
        try:
            out[name] = bb_replay.replay(prof, over, blk["rec"])
        except Exception as e:                                         # 2D 쪽이 바뀌어도 3D 비교는 계속
            print("  (2D 기준 %s 실패: %s)" % (name, str(e)[:80]))
    return out


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", type=int, default=200)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--set", default="", help="world 값 고정: 이름=값,이름=값 (범위 대신 그 값으로)")
    ap.add_argument("--range", default="", help="범위 바꾸기: 이름=아래:위,이름=아래:위")
    ap.add_argument("--json", default="")
    ap.add_argument("--npz", default="")
    ap.add_argument("--no2d", action="store_true")
    ap.add_argument("--only", default="", help="이 글자가 들어간 묶음만 (쉼표로 여러 개)")
    ap.add_argument("--pivot", action="store_true", help="기록 없이 모형만: 직진하다 최대 조향을 걸었을 때 회전이 붙는 속도를 사양별로")
    args = ap.parse_args()
    try:
        import mujoco
        from mujoco import rollout
    except ImportError as e:
        sys.exit("MuJoCo 가 없는 파이썬입니다 (%s). ~/.venvs/lfsim3d/bin/python 으로 실행하세요." % e)
    nthread = os.cpu_count()
    fixed = dict((k, float(v)) for k, v in (a.split("=") for a in args.set.split(",") if a))
    result, dump, cache = {"worlds": args.worlds, "sets": {}}, {}, {}

    def prepare(fname):
        """사양 파일 → (사양, 월드들, 모형들). 0번 월드 = 모든 값이 범위 가운데. 같은 seed 면 사양이 달라도 같은 자리에서 뽑는다."""
        if fname not in cache:
            spec = R.load_spec(os.path.join(R.DATA, fname))
            for a in (x for x in args.range.split(",") if x):
                k, v = a.split("=")
                spec["unknown"][k][:2] = [float(x) for x in v.split(":")]
            worlds = [R.mid_world(spec)] + R.sample_worlds(spec, args.worlds, args.seed)
            for w in worlds:
                w.update(fixed)
            cache[fname] = (spec, worlds, [mujoco.MjModel.from_xml_string(R.build_xml(spec, w, DT)) for w in worlds])
        return cache[fname]

    print("월드 %d개 + 가운데 값 월드 · 스텝 %.1f ms · 코어 %d개" % (args.worlds, DT * 1000, nthread))
    only = [x for x in args.only.split(",") if x]
    for sname, cfg in SETS.items():
        if only and not any(o in sname for o in only):
            continue
        spec, worlds, models = prepare(cfg["spec"])
        keys = list(spec["unknown"])
        blks = [load(*it) for it in cfg["items"]]
        t0 = time.time()
        real, pred, steer, refs, statics, ons = [], [], [], {}, [], []
        steps = 0
        for bi, blk in enumerate(blks):
            p, sim, tau = replay(models, worlds, blk, nthread)
            steps += sim.shape[0] * sim.shape[1]
            m = blk["use"]
            real.append(blk["yaw"][m]); pred.append(p[:, m]); steer.append(blk["steer"][m])
            ref_now = {} if args.no2d or not cfg.get("ref2d", True) else ref_2d(blk)
            for k, v in ref_now.items():
                refs.setdefault(k, []).append(v[m])
            ok, mean = hold_mask(blk)
            ok &= m
            sg = np.where(mean < 0, 1.0, -1.0)                         # 조향 − = 왼쪽 = 요 +  → 명령 쪽으로 도는 요
            statics.append((np.abs(mean[ok]), sg[ok] * blk["yaw"][ok], sg[ok] * p[:, ok]))
            for i in onsets(blk):
                if not blk["use"][i] or blk["t"][i] + 0.16 > blk["t"][blk["use"]][-1]:
                    continue
                s = 1.0 if blk["steer"][i] < 0 else -1.0
                row = []
                for ms in (0, 40, 80, 120, 160):
                    j = int(np.argmin(np.abs(blk["t"] - (blk["t"][i] + ms / 1000.0))))
                    row.append((s * blk["yaw"][j], s * p[:, j]))
                ons.append(row)
            dump["%s|%d" % (sname, bi)] = dict(spec=cfg["spec"], t=blk["t"], real=blk["yaw"], steer=blk["steer"], pred=p.astype(np.float32), name=blk["name"], use=blk["use"],
                                              ref2d=np.stack(list(ref_now.values())) if ref_now else np.zeros((0, len(blk["t"]))),
                                              v=np.stack([np.interp(blk["t"], tau, sim[i, :, 1]) for i in range(len(worlds))]).astype(np.float32))
        dt_run = time.time() - t0
        real, pred, steer = np.concatenate(real), np.concatenate(pred, 1), np.concatenate(steer)
        ens = pred[1:]
        lo, hi, p5, p50, p95 = ens.min(0), ens.max(0), np.percentile(ens, 5, 0), np.median(ens, 0), np.percentile(ens, 95, 0)
        err = np.sqrt(np.mean((ens - real) ** 2, 1))
        order = np.argsort(err)
        res = dict(
            seconds=float(sum(b["t"][-1] for b in blks)), records=int(len(real)), real_rms=rms(real),
            cover_full=float(np.mean((real >= lo - 4) & (real <= hi + 4))), cover_90=float(np.mean((real >= p5 - 4) & (real <= p95 + 4))),
            width_full=float(np.median(hi - lo)), width_90=float(np.median(p95 - p5)),
            rms_median=rms(p50 - real), rms_mid_world=rms(pred[0] - real), rms_best=float(err[order[0]]), rms_worst=float(err[order[-1]]),
            rms_world_median=float(np.median(err)), rms_2d={k: rms(np.concatenate(v) - real) for k, v in refs.items()},
            corr_median=float(np.corrcoef(p50, real)[0, 1]),
            abs_median=float(np.median(np.abs(p50 - real))), abs_p90=float(np.percentile(np.abs(p50 - real), 90)),
            abs_2d={k: [float(np.median(np.abs(np.concatenate(v) - real))), float(np.percentile(np.abs(np.concatenate(v) - real), 90))] for k, v in refs.items()},
        )
        res["blocks"] = [dict(name=b["name"], seconds=float(b["t"][-1]), lifted=int(b["lifted"]), used=int(b["use"].sum())) for b in blks]
        print("\n== %s: %d판 %.1f초 · 비교한 기록 %d개(%.1f초) · 계산 %.1f초 (%.2f백만 스텝/초)" % (
            sname, len(blks), res["seconds"], res["records"], res["records"] * 0.0042, dt_run, steps / dt_run / 1e6))
        print("   " + " / ".join("%s %.1f초%s" % (b["name"], b["seconds"], " (끝에 들림)" if b["lifted"] else "") for b in res["blocks"]))
        print("   실기 요의 크기(RMS) %.0f °/s" % res["real_rms"])
        print("   실기 값이 예측 범위 안: 전체 범위 %.0f%% (범위 폭 중앙 %.0f °/s) · 가운데 90%% 범위 %.0f%% (폭 %.0f °/s)" % (
            res["cover_full"] * 100, res["width_full"], res["cover_90"] * 100, res["width_90"]))
        print("   실기와의 차이(RMS °/s): 월드들의 중앙값 예측 %.0f · 가운데 값 월드 %.0f · 가장 잘 맞는 월드 %.0f · 가장 안 맞는 월드 %.0f · 월드별 차이의 중앙 %.0f" % (
            res["rms_median"], res["rms_mid_world"], res["rms_best"], res["rms_worst"], res["rms_world_median"]))
        print("   중앙값 예측의 절대 차이: 중앙 %.0f °/s · 90%% 지점 %.0f °/s · 실기와의 상관 %.3f" % (res["abs_median"], res["abs_p90"], res["corr_median"]))
        if res["rms_2d"]:
            print("   같은 기록에서 기존 2D 모형(실기에 맞춘 것): " + " · ".join("%s RMS %.0f (절대 차이 중앙 %.0f · 90%% %.0f)" % (k, v, *res["abs_2d"][k]) for k, v in res["rms_2d"].items()))
        # 어느 모르는 값이 차이를 좌우하나
        cor = sorted(((spearman(np.array([w[k] for w in worlds[1:]]), err), k) for k in keys), key=lambda x: -abs(x[0]))
        res["sensitivity"] = [(k, c) for c, k in cor]
        print("   차이를 좌우하는 값(순위 상관, − = 클수록 잘 맞음): " + " · ".join("%s %+.2f" % (k, c) for c, k in cor[:6]))
        best = worlds[1 + order[0]]
        res["best_world"] = {k: best[k] for k in keys}
        print("   가장 잘 맞는 월드: " + " · ".join("%s %.3g" % (k, best[k]) for _, k in cor[:6]))
        # 조향이 일정할 때의 요 (정적 관계)
        a = np.concatenate([s[0] for s in statics]); yr = np.concatenate([s[1] for s in statics]); yp = np.concatenate([s[2] for s in statics], 1)
        print("   조향이 0.1초 동안 일정했던 순간의 요 (명령 쪽 +, 중앙값 °/s)")
        res["static"] = []
        for b0 in range(0, 100, 10):
            mk = (a >= b0) & (a < b0 + 10) if b0 < 90 else (a >= 90)
            if mk.sum() < 15:
                continue
            med = np.median(yp[1:, mk], 1)
            row = dict(steer=b0, n=int(mk.sum()), real=float(np.median(yr[mk])), model_median=float(np.median(med)), model_lo=float(med.min()), model_hi=float(med.max()))
            res["static"].append(row)
            print("     |조향| %2d~%-3d %4d개: 실기 %+5.0f · 모형 %+5.0f (월드 범위 %+5.0f ~ %+5.0f)%s" % (
                b0, b0 + 9 if b0 < 90 else 100, row["n"], row["real"], row["model_median"], row["model_lo"], row["model_hi"],
                "" if row["model_lo"] - 4 <= row["real"] <= row["model_hi"] + 4 else "  ← 범위 밖"))
        # 큰 조향이 갑자기 걸린 뒤 회전이 붙는 속도
        if ons:
            print("   조향이 작다가 최대로 바뀐 순간 %d번: 그 뒤의 요 (명령 쪽 +, 평균 °/s)" % len(ons))
            res["onset"] = []
            for c, ms in enumerate((0, 40, 80, 120, 160)):
                r_ = float(np.mean([row[c][0] for row in ons]))
                mm = np.mean([row[c][1] for row in ons], 0)[1:]
                res["onset"].append(dict(ms=ms, real=r_, model_median=float(np.median(mm)), model_lo=float(mm.min()), model_hi=float(mm.max())))
                print("     %3d ms 뒤: 실기 %+5.0f · 모형 %+5.0f (월드 범위 %+5.0f ~ %+5.0f)" % (ms, r_, np.median(mm), mm.min(), mm.max()))
        result["sets"][sname] = res
    if args.pivot:
        print("\n== 모형만: 직진 0.5초 뒤 조향을 걸고 유지 (요 °/s, 월드들의 중앙값과 5~95% 범위)")
        result["pivot"] = {}
        for fname in sorted({c["spec"] for c in SETS.values()}):
            spec, worlds, models = prepare(fname)
            for st in (80, 95):
                t = np.arange(0, 1.1001, 0.004)
                duty = np.array([R.duties(-st if x >= 0.5 else 0, 100) for x in t])
                p, sim, tau = replay(models, worlds, dict(t=t, duty=duty), nthread)
                row = {}
                for ms in (60, 120, 160, 300, 600):
                    v = p[1:, int(round((0.5 + ms / 1000.0) / 0.004))]
                    row[ms] = [float(np.median(v)), float(np.percentile(v, 5)), float(np.percentile(v, 95))]
                result["pivot"]["%s|%d" % (fname, st)] = row
                print("   %-26s 조향 %d: " % (fname, st) + " · ".join("%d ms %.0f (%.0f~%.0f)" % (ms, *row[ms]) for ms in row))
    rollout.shutdown_persistent_pool()
    spec = R.load_spec()
    result["unknown"] = {k: spec["unknown"][k][:2] for k in spec["unknown"]}
    if args.json:
        json.dump(result, open(args.json, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    if args.npz:
        flat = {}
        for k, v in dump.items():
            for kk, vv in v.items():
                flat["%s|%s" % (k, kk)] = vv
        for fname, (spec, worlds, _) in cache.items():
            flat["worlds|" + fname] = np.array([[w[k] for k in spec["unknown"]] for w in worlds])
        flat["keys"] = np.array(list(spec["unknown"]))
        np.savez_compressed(args.npz, **flat)


if __name__ == "__main__":
    main()
