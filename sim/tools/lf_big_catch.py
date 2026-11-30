# 시뮬에서 '강제 회전이 라인을 지나쳐 되돌아오는' 비율을 실기 블랙박스와 같은 기준으로 잰다 (큰 트랙 한 바퀴)
#   python3 sim/tools/lf_big_catch.py [판 수] [amp] ["{'cmd_lag_ms': 37.0}"] [케이스 이름,…]
#   실기(2026-10-31, 11-14 블랙박스 5개): 회전의 40~55%가 지나침, 되돌아오는 시간 16~31%, 회전 끝 속도 300~390°/s ↔ 시뮬(지연 37ms): 14~26%, 6~11%, 약 290°/s
#   → 시뮬은 '지나쳐 되돌아오기'를 실기의 1/3쯤으로만 낸다. 회전 관련 상수를 시뮬만 보고 고르면 실기에서 안 맞을 수 있음
import sys, os, builtins, multiprocessing as mp
import lf_big_bright as V
lfb, np = V.lfb, V.np
HEAD = "import builtins\nDB2 = []\nbuiltins._DB2 = DB2\n"
INS = "        DB2.append((now, 1 if was_off else 0, bank_dir, __import__('core').SIM._w_true * 57.3))\n"
A = "        steering_dc(steer, power)\n\n\n"
_orig = lfb.fin_src
lfb.fin_src = lambda p, s: HEAD + _orig(p, s)


def run(job):
    c, k = job
    c = dict(c, subs=list(c.get("subs", [])) + [[A, INS + A]])
    V.SimB.AMP = float(c.get("amp", 0.0))
    r = lfb.one((c, "big", k, 40.0))
    D = np.array(builtins._DB2, float)
    if r["lap"] != r["lap"] or len(D) < 100:
        return None
    segs = []
    for i in range(1, len(D)):
        rot = D[i, 1] > 0
        d = int(D[i, 2]) if rot else 0
        dt = D[i, 0] - D[i - 1, 0]
        if segs and segs[-1][0] == rot and segs[-1][2] == d:
            segs[-1][1] += dt
            segs[-1][3] = abs(D[i, 3])
        else:
            segs.append([rot, dt, d, abs(D[i, 3])])
    ye = sorted(x[3] for x in segs if x[0] and x[1] >= 30)
    tot = sum(x[1] for x in segs)
    rot = sum(x[1] for x in segs if x[0])
    nrot = sum(1 for x in segs if x[0] and x[1] >= 30)
    n = waste = 0
    for i, x in enumerate(segs):
        if x[0] and i >= 2 and segs[i - 1][1] < 100 and segs[i - 2][0] and segs[i - 2][2] == -x[2] and segs[i - 2][1] >= 30:
            waste += x[1] + segs[i - 1][1]
            n += 1
    return (c["name"], r["lap"], rot / tot, nrot, n, waste / tot, ye[len(ye) // 2] if ye else 0.0)


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 12
    amp = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    force = eval(sys.argv[3]) if len(sys.argv) > 3 else {}      # 예: "{'cmd_lag_ms': 37.0}"
    VAL = [["VALUE=[85, 12, 150, 12, 89, 12]", "VALUE=[34, 6, 22, 3, 21, 3]"]]
    cases = [{"name": "v3", "kind": "fin", "path": "dist/spike_final_2x_v3.py", "robot": "2x", "amp": amp},
             {"name": "옛 완성판", "kind": "fin", "path": "dist/spike_final_2x.py", "robot": "2x", "amp": amp},
             {"name": "v4", "kind": "fin", "path": "dist/spike_final_2x_v4_abc.py", "robot": "2x", "amp": amp, "subs": VAL, "over": {"sensor_ports": ["A", "C", "B"]}}]
    if os.path.exists(os.path.join(V.ROOT, "dist/spike_final_2x_v5_abc.py")):
        SUBS5 = eval(os.environ.get("V5SUBS", "[]"))        # 예: V5SUBS='[["ST_RET = const(50)", "ST_RET = const(65)"]]'
        cases.append({"name": "v5", "kind": "fin", "path": "dist/spike_final_2x_v5_abc.py", "robot": "2x", "amp": amp, "subs": VAL + SUBS5, "over": {"sensor_ports": ["A", "C", "B"]}})
    if len(sys.argv) > 4:
        cases = [c for c in cases if c["name"] in sys.argv[4].split(",")]
    if len(sys.argv) > 4:
        cases = [c for c in cases if c["name"] in sys.argv[4].split(",")]
    cases = [dict(c, force=force) for c in cases]
    jobs = [(c, k) for c in cases for k in range(n)]
    with mp.Pool(max(1, os.cpu_count() - 1)) as pool:
        res = [r for r in pool.map(run, jobs, chunksize=1) if r]
    for c in cases:
        rs = [r for r in res if r[0] == c["name"]]
        if not rs:
            continue
        m = lambda j: sum(r[j] for r in rs) / len(rs)
        print("%-10s 완주 %2d판  한 바퀴 %5.2f s  강제회전 %2.0f%%  회전 %4.1f번 중 지나쳐 되돌아옴 %4.1f번 (%2.0f%%)  되돌아오는 시간 %4.1f%%  회전 끝 속도 %3.0f °/s" % (
            c["name"], len(rs), m(1), 100 * m(2), m(3), m(4), 100 * m(4) / max(1e-9, m(3)), 100 * m(5), m(6)))
