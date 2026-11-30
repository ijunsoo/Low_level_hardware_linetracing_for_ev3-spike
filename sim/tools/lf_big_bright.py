# 큰 트랙 시뮬 + '모터 힘에 따라 센서 밝기가 변하는' 방해 모형 (2026-11-14 좁힌 2배 로봇 실기: 흰 바닥 값이 출발 때의 60~140%로 출렁임)
#   python3 sim/tools/lf_big_bright.py 설정.json [결과.json]   — 설정은 lf_bigrun.py와 같고 케이스마다 "amp"(0 = 끔, 1 = 실기보다 센 편)를 더함
#   A·B·C 배선 파일은 "over": {"sensor_ports": ["A", "C", "B"]}, VALUE는 "subs"로 시뮬 값 [34, 6, 22, 3, 21, 3]으로 바꿔 줄 것
import sys, os, json, math, multiprocessing as mp, importlib.util
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
spec = importlib.util.spec_from_file_location("lfb", ROOT + "/sim/tools/lf_bigrun.py")
lfb = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lfb)
core, np = lfb.core, lfb.np


class SimB(lfb.Sim2):
    AMP = 0.0

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self._bt = 0.0
        self._tq = [0.0, 0.0]
        self._u = 0.0
        self._yw = 0.0
        self._wmax = abs(self._target_fwd(100.0))

    def sensor_read(self, port):
        v = super().sensor_read(port)
        amp = self.AMP
        if amp <= 0:
            return v
        dt = self.t - self._bt
        self._bt = self.t
        a = math.exp(-dt / 0.03) if dt > 0 else 1.0
        dl, dr = self._side_fwd('L'), self._side_fwd('R')
        ql = (self._target_fwd(dl) - self.wl) / self._wmax       # 모터가 미는 힘 (＋ = 앞으로 밀어 앞이 들림)
        qr = (self._target_fwd(dr) - self.wr) / self._wmax
        self._tq[0] = ql + (self._tq[0] - ql) * a
        self._tq[1] = qr + (self._tq[1] - qr) * a
        u = (dl + dr) / 200.0
        self._u = u + (self._u - u) * a
        yw = math.degrees(getattr(self, "_w_true", 0.0)) / 200.0  # 회전 중 바깥 바퀴 쪽이 들림
        self._yw = yw + (self._yw - yw) * a
        tc = (self._tq[0] + self._tq[1]) / 2.0
        i = self._port_idx[port]
        if i == 0:
            f = 0.65 * tc + 0.6 * (self._tq[0] - tc) + 0.15 * self._u + 0.2 * min(1.0, max(0.0, -self._yw))
        elif i == 1:
            f = 0.65 * tc + 0.6 * (self._tq[1] - tc) + 0.08 * self._u + 0.2 * min(1.0, max(0.0, self._yw))
        else:
            f = 0.65 * tc + 0.10 * self._u
        f = min(1.5, max(0.05, 1.0 - amp * f))
        return int(round(v * f)) if isinstance(v, (int, np.integer)) else v * f


lfb.Sim2 = SimB


def one2(job):
    SimB.AMP = float(job[0].get("amp", 0.0))
    return lfb.one(job)


if __name__ == "__main__":
    cfg = json.load(open(sys.argv[1], encoding="utf-8"))
    jobs = [(c, tr, k, cfg.get("limit", 60.0)) for c in cfg["cases"] for tr in cfg["tracks"] for k in range(cfg["worlds"])]
    with mp.Pool(max(1, os.cpu_count() - 1)) as pool:
        res = pool.map(one2, jobs, chunksize=1)
    if len(sys.argv) > 2:
        json.dump(res, open(sys.argv[2], "w"))
    for c in cfg["cases"]:
        rs = [r for r in res if r["name"] == c["name"]]
        laps = sorted(r["lap"] for r in rs if r["lap"] == r["lap"])
        why = {}
        for r in rs:
            if r["lap"] != r["lap"]:
                why[str(r["reason"])[:40]] = why.get(str(r["reason"])[:40], 0) + 1
        lost = [r.get("lost", float("nan")) for r in rs if r["lap"] == r["lap"]]
        print("%-22s 완주 %2d/%2d  한 바퀴 중앙 %6.2f s (최소 %5.2f)  놓친 시간 %4.1f%%  평균 진행 %4.2f  실패: %s" % (
            c["name"], len(laps), len(rs), laps[len(laps) // 2] if laps else float("nan"), laps[0] if laps else float("nan"),
            100 * float(np.nanmean(lost)) if lost else float("nan"), float(np.mean([r["prog"] for r in rs])), why))
