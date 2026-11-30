# EV3 모형에서 기어를 지금의 1.5배(2.0 → 3.0)로 올렸을 때: 가정 두 가지로 평가
#   A: 가속 시정수 0.18초 (기어² 에 비례해 느려지는 부분만) · 회전 손실 그대로 (모터 4개라 회전 힘은 남는다고 봄)
#   B: 가속 시정수 0.26초 · 회전 손실 1.3배 (비관적)
import sys, os, json, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import venue as V, fin
WHEEL, TRACK, WEFF0 = 80.0, 205.0, 1.33 * 1.067
MODELS = {"now": dict(gear=2.0, tau=0.115, wm=1.0), "A": dict(gear=3.0, tau=0.18, wm=1.0), "B": dict(gear=3.0, tau=0.26, wm=1.3),
          "A25": dict(gear=2.5, tau=0.145, wm=1.0)}


def yaw_k(m):
    md = MODELS[m]
    return int(round((math.pi * WHEEL / 360.0 * md["gear"]) / (TRACK * WEFF0 * md["wm"]) * 57295.8))


def case(model, name, p):
    md = MODELS[model]
    c = fin.case("ev3", name, p, extra=[["YAW_ENC_K=245", "YAW_ENC_K=%d" % yaw_k(model)]])
    c["over"] = {"gear_ratio": md["gear"], "motor_tau_s": md["tau"], "motor_tau_dn_s": md["tau"]}
    c["wmul"] = 1.067 * md["wm"]
    return c


if __name__ == "__main__":
    spec = eval(open(sys.argv[1], encoding="utf-8").read())
    models = sys.argv[2].split(",")
    n = int(sys.argv[3]); k0 = int(sys.argv[4])
    tracks = tuple(sys.argv[5].split(",")) if len(sys.argv) > 5 else ("venue@1.45",)
    for m in models:
        cases = [case(m, "%s | %s" % (nm, m), p) for nm, p in spec]
        for tr in tracks:
            print("모형", m, MODELS[m], "YAW_ENC_K", yaw_k(m), "| 트랙", tr)
            V.show(V.run(cases, list(range(k0, k0 + n)), tracks=(tr,)), cases)
